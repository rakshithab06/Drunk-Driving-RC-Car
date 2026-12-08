#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

#include <librealsense2/rs.h>
#include <librealsense2/h/rs_pipeline.h>
#include <librealsense2/h/rs_frame.h>
#include <librealsense2/h/rs_sensor.h>

static void ck(rs2_error *e){
    if(e){
        fprintf(stderr,"rs2 error: %s (%s:%s)\n",
            rs2_get_error_message(e),
            rs2_get_failed_function(e),
            rs2_get_failed_args(e));
        exit(1);
    }
}

int main(void){
    rs2_error *e = NULL;

    rs2_context *ctx = rs2_create_context(RS2_API_VERSION, &e); ck(e);
    rs2_device_list *dl = rs2_query_devices(ctx, &e); ck(e);
    int ndev = rs2_get_device_count(dl, &e); ck(e);
    printf("Devices found: %d\n", ndev);
    if (ndev == 0) { rs2_delete_device_list(dl); rs2_delete_context(ctx); return 0; }

    rs2_pipeline *pipe = rs2_create_pipeline(ctx, &e); ck(e);
    rs2_config *cfg = rs2_create_config(&e); ck(e);
    rs2_config_enable_stream(cfg, RS2_STREAM_DEPTH, 0, 640, 480, RS2_FORMAT_Z16, 30, &e); ck(e);
    rs2_pipeline_profile *prof = rs2_pipeline_start_with_config(pipe, cfg, &e); ck(e);

    // Wait for frames with a couple retries to avoid empty sets
    rs2_frame *fs = NULL;
    for (int tries = 0; tries < 3 && !fs; ++tries) {
        fs = rs2_pipeline_wait_for_frames(pipe, 5000, &e); ck(e);
        if (!fs) continue;
        if (!rs2_is_frame_extendable_to(fs, RS2_EXTENSION_COMPOSITE_FRAME, &e) || e) {
            // Not a frameset; assume it's already a depth frame
            break;
        }
        // If it is composite, we’ll iterate below.
    }

    rs2_frame *depth = NULL;

    if (rs2_is_frame_extendable_to(fs, RS2_EXTENSION_COMPOSITE_FRAME, &e) && !e) {
        // Iterate embedded frames to find the DEPTH frame
        int count = rs2_embedded_frames_count(fs, &e); ck(e);
        for (int i = 0; i < count; ++i) {
            rs2_frame *f = rs2_extract_frame(fs, i, &e); ck(e);

            const rs2_stream_profile *sp = rs2_get_frame_stream_profile(f, &e); ck(e);
            rs2_stream stream; rs2_format fmt; int idx, uid, fps;
            rs2_get_stream_profile_data(sp, &stream, &fmt, &idx, &uid, &fps, &e); ck(e);

            if (stream == RS2_STREAM_DEPTH) {
                depth = f; // keep
                // (no rs2_delete_stream_profile: it's const and owned by the frame)
                break;
            } else {
                rs2_release_frame(f);
            }
        }
        if (!depth) { fprintf(stderr,"No depth frame in frameset\n"); rs2_release_frame(fs); goto cleanup; }
    } else {
        // Not composite; treat fs as the depth frame
        depth = fs;  // use directly
    }

    // Depth units (meters per unit)
    float scale = 0.001f;
    {
        const rs2_device *dev = rs2_pipeline_profile_get_device(prof, &e); ck(e);
        rs2_sensor_list *sl = rs2_query_sensors(dev, &e); ck(e);
        int sc = rs2_get_sensors_count(sl, &e); ck(e);
        for (int i=0;i<sc;i++){
            rs2_sensor *s = rs2_create_sensor(sl, i, &e); ck(e);
            if (rs2_is_sensor_extendable_to(s, RS2_EXTENSION_DEPTH_SENSOR, &e) && !e) {
                scale = rs2_get_option((rs2_options*)s, RS2_OPTION_DEPTH_UNITS, &e); ck(e);
                rs2_delete_sensor(s); break;
            }
            rs2_delete_sensor(s);
        }
        rs2_delete_sensor_list(sl);
        rs2_delete_device((rs2_device*)dev);
    }

    int w = rs2_get_frame_width(depth, &e);  ck(e);
    int h = rs2_get_frame_height(depth, &e); ck(e);
    const uint16_t *pix = (const uint16_t*)rs2_get_frame_data(depth, &e); ck(e);

    int cx = w/2, cy = h/2;
    float dist_m = pix[cy*w + cx] * scale;
    printf("Center depth: %.3f m at (%d,%d)\n", dist_m, cx, cy);

    // Release frames
    if (depth == fs) {
        rs2_release_frame(fs);
    } else {
        rs2_release_frame(depth);
        rs2_release_frame(fs);
    }

cleanup:
    rs2_pipeline_stop(pipe, &e); ck(e);
    rs2_delete_pipeline_profile(prof);
    rs2_delete_config(cfg);
    rs2_delete_pipeline(pipe);
    rs2_delete_device_list(dl);
    rs2_delete_context(ctx);
    return 0;
}
