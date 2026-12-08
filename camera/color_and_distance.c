// color_and_distance.c — D435 color (red/green/yellow) + obstacle distance in C
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#include <librealsense2/rs.h>
#include <librealsense2/h/rs_pipeline.h>
#include <librealsense2/h/rs_frame.h>
#include <librealsense2/h/rs_sensor.h>
#include <librealsense2/h/rs_processing.h>

#define CLAMP(x,lo,hi) ((x)<(lo)?(lo):((x)>(hi)?(hi):(x)))
#define SWAP(a,b) do{ __typeof__(a)_t=(a); (a)=(b); (b)=_t; }while(0)

static void ck(rs2_error *e){
    if(e){
        fprintf(stderr,"rs2 error: %s (%s:%s)\n",
            rs2_get_error_message(e),
            rs2_get_failed_function(e),
            rs2_get_failed_args(e));
        exit(1);
    }
}

// BGR -> HSV (H:0..360, S,V:0..1)
static void bgr_to_hsv(uint8_t B, uint8_t G, uint8_t R, float *H, float *S, float *V){
    float r = R/255.f, g = G/255.f, b = B/255.f;
    float cmax = r; if(g>cmax) cmax=g; if(b>cmax) cmax=b;
    float cmin = r; if(g<cmin) cmin=g; if(b<cmin) cmin=b;
    float delta = cmax - cmin;
    float h=0.f;

    if(delta < 1e-6f) h = 0.f;
    else if(cmax == r) h = 60.f * fmodf(((g - b) / delta), 6.f);
    else if(cmax == g) h = 60.f * (((b - r) / delta) + 2.f);
    else               h = 60.f * (((r - g) / delta) + 4.f);
    if(h < 0) h += 360.f;

    float s = (cmax <= 1e-6f) ? 0.f : (delta / cmax);
    *H = h; *S = s; *V = cmax;
}

// simple HSV thresholds
static int is_red(float H,float S,float V){
    return ((H>=0 && H<=15) || (H>=345 && H<360)) && S>0.45f && V>0.2f;
}
static int is_yellow(float H,float S,float V){
    return (H>=20 && H<=50) && S>0.45f && V>0.25f;
}
static int is_green(float H,float S,float V){
    return (H>=70 && H<=160) && S>0.35f && V>0.2f;
}

static float median5x5_depth_m(const uint16_t *d, int w, int h, int cx, int cy, float scale){
    uint16_t buf[25]; int n=0;
    for(int dy=-2; dy<=2; ++dy){
        int y=cy+dy; if(y<0||y>=h) continue;
        for(int dx=-2; dx<=2; ++dx){
            int x=cx+dx; if(x<0||x>=w) continue;
            uint16_t v = d[y*w + x];
            if(v>0) buf[n++] = v;
        }
    }
    if(n==0) return 0.f;
    for(int i=0;i<n;i++)
        for(int j=i+1;j<n;j++)
            if(buf[j] < buf[i]) SWAP(buf[j], buf[i]);
    return buf[n/2] * scale;
}

int main(void){
    rs2_error *e = NULL;

    // Context & device check
    rs2_context *ctx = rs2_create_context(RS2_API_VERSION, &e); ck(e);
    rs2_device_list *dl = rs2_query_devices(ctx, &e); ck(e);
    int ndev = rs2_get_device_count(dl, &e); ck(e);
    if(ndev == 0){
        fprintf(stderr,"No RealSense device found.\n");
        rs2_delete_device_list(dl); rs2_delete_context(ctx);
        return 1;
    }

    // Pipeline + config
    rs2_pipeline *pipe = rs2_create_pipeline(ctx, &e); ck(e);
    rs2_config *cfg = rs2_create_config(&e); ck(e);
    int W=640, H=480, FPS=30;
    rs2_config_enable_stream(cfg, RS2_STREAM_COLOR, 0, W, H, RS2_FORMAT_BGR8, FPS, &e); ck(e);
    rs2_config_enable_stream(cfg, RS2_STREAM_DEPTH, 0, W, H, RS2_FORMAT_Z16, FPS, &e); ck(e);

    rs2_pipeline_profile *prof = rs2_pipeline_start_with_config(pipe, cfg, &e); ck(e);

    // Align depth->color: processing block + output queue
    rs2_processing_block *align_to_color = rs2_create_align(RS2_STREAM_COLOR, &e); ck(e);
    rs2_frame_queue *align_q = rs2_create_frame_queue(1, &e); ck(e);
    rs2_start_processing_queue(align_to_color, align_q, &e); ck(e);

    // Turn on emitter & decent laser power
    {
        const rs2_device *dev = rs2_pipeline_profile_get_device(prof, &e); ck(e);
        rs2_sensor_list *sl = rs2_query_sensors(dev, &e); ck(e);
        int sc = rs2_get_sensors_count(sl, &e); ck(e);
        for(int i=0;i<sc;i++){
            rs2_sensor *s = rs2_create_sensor(sl, i, &e); ck(e);
            if(rs2_is_sensor_extendable_to(s, RS2_EXTENSION_DEPTH_SENSOR, &e) && !e){
                if(rs2_supports_option((rs2_options*)s, RS2_OPTION_EMITTER_ENABLED, &e) && !e)
                    rs2_set_option((rs2_options*)s, RS2_OPTION_EMITTER_ENABLED, 1.f, &e), ck(e);
                if(rs2_supports_option((rs2_options*)s, RS2_OPTION_LASER_POWER, &e) && !e){
                    float mn,mx,st,df;
                    rs2_get_option_range((rs2_options*)s, RS2_OPTION_LASER_POWER, &mn,&mx,&st,&df, &e); ck(e);
                    rs2_set_option((rs2_options*)s, RS2_OPTION_LASER_POWER, mx*0.8f, &e); ck(e);
                }
            }
            rs2_delete_sensor(s);
        }
        rs2_delete_sensor_list(sl);
        rs2_delete_device((rs2_device*)dev);
    }

    // Depth scale
    float depth_scale = 0.001f;
    {
        const rs2_device *dev = rs2_pipeline_profile_get_device(prof, &e); ck(e);
        rs2_sensor_list *sl = rs2_query_sensors(dev, &e); ck(e);
        int sc = rs2_get_sensors_count(sl, &e); ck(e);
        for(int i=0;i<sc;i++){
            rs2_sensor *s = rs2_create_sensor(sl, i, &e); ck(e);
            if(rs2_is_sensor_extendable_to(s, RS2_EXTENSION_DEPTH_SENSOR, &e) && !e){
                depth_scale = rs2_get_option((rs2_options*)s, RS2_OPTION_DEPTH_UNITS, &e); ck(e);
                rs2_delete_sensor(s); break;
            }
            rs2_delete_sensor(s);
        }
        rs2_delete_sensor_list(sl);
        rs2_delete_device((rs2_device*)dev);
    }
    printf("Depth scale: %f m/unit\n", depth_scale);

    // Warm-up: drop first frames
    for(int i=0;i<20;i++){
        rs2_frame *tmp = rs2_pipeline_wait_for_frames(pipe, 2000, &e); ck(e);
        rs2_release_frame(tmp);
    }

    while(1){
        // Get frames; feed align block; get aligned output from queue
        rs2_frame *fs = rs2_pipeline_wait_for_frames(pipe, 5000, &e); ck(e);
        rs2_process_frame(align_to_color, fs, &e); ck(e);
        rs2_release_frame(fs);

        rs2_frame *aligned = rs2_wait_for_frame(align_q, 5000, &e); ck(e);
        if(!aligned){ fprintf(stderr,"Align produced no output\n"); continue; }

        // Extract aligned depth + color
        const uint16_t *depth = NULL;
        const uint8_t  *bgr   = NULL;
        int dw=0, dh=0, cw=0, ch=0;

        if(rs2_is_frame_extendable_to(aligned, RS2_EXTENSION_COMPOSITE_FRAME, &e) && !e){
            int count = rs2_embedded_frames_count(aligned, &e); ck(e);
            for(int i=0;i<count;i++){
                rs2_frame *f = rs2_extract_frame(aligned, i, &e); ck(e);
                const rs2_stream_profile *sp = rs2_get_frame_stream_profile(f, &e); ck(e);
                rs2_stream stream; rs2_format fmt; int idx, uid, fps;
                rs2_get_stream_profile_data(sp, &stream, &fmt, &idx, &uid, &fps, &e); ck(e);

                if(stream == RS2_STREAM_DEPTH){
                    depth = (const uint16_t*)rs2_get_frame_data(f, &e); ck(e);
                    dw = rs2_get_frame_width(f, &e);  ck(e);
                    dh = rs2_get_frame_height(f, &e); ck(e);
                } else if(stream == RS2_STREAM_COLOR){
                    bgr = (const uint8_t*)rs2_get_frame_data(f, &e); ck(e);
                    cw = rs2_get_frame_width(f, &e);  ck(e);
                    ch = rs2_get_frame_height(f, &e); ck(e);
                }
                rs2_release_frame(f);
            }
        }
        if(!(depth && bgr && dw==cw && dh==ch)){
            rs2_release_frame(aligned);
            fprintf(stderr,"Missing or misaligned frames; continuing...\n");
            continue;
        }

        // Color detection (downsampled)
        int step = 2;
        long rx=0, ry=0, rc=0;
        long gx=0, gy=0, gc=0;
        long yx=0, yy=0, yc=0;

        for(int y=0; y<ch; y+=step){
            const uint8_t *row = bgr + y*cw*3;
            for(int x=0; x<cw; x+=step){
                const uint8_t *p = row + x*3;
                float H,S,V; bgr_to_hsv(p[0], p[1], p[2], &H,&S,&V);
                if(is_red(H,S,V)){ rx+=x; ry+=y; rc++; }
                else if(is_green(H,S,V)){ gx+=x; gy+=y; gc++; }
                else if(is_yellow(H,S,V)){ yx+=x; yy+=y; yc++; }
            }
        }

        const char *color_name = "none";
        int cx=-1, cy=-1;
        long maxc = 0;
        if(rc>maxc){ maxc=rc; color_name="red";    cx=(int)(rx/rc); cy=(int)(ry/rc); }
        if(gc>maxc){ maxc=gc; color_name="green";  cx=(int)(gx/gc); cy=(int)(gy/gc); }
        if(yc>maxc){ maxc=yc; color_name="yellow"; cx=(int)(yx/yc); cy=(int)(yy/yc); }

        float color_dist_m = 0.f;
        if(maxc>50 && cx>=0 && cy>=0){
            color_dist_m = median5x5_depth_m(depth, dw, dh, cx, cy, depth_scale);
        }

        // Obstacle distance in central ROI (100x100)
        int roi = 50;
        int x0 = CLAMP(dw/2 - roi, 0, dw-1);
        int x1 = CLAMP(dw/2 + roi, 0, dw-1);
        int y0 = CLAMP(dh/2 - roi, 0, dh-1);
        int y1 = CLAMP(dh/2 + roi, 0, dh-1);
        uint16_t minz = 0;
        for(int y=y0; y<=y1; ++y){
            const uint16_t *row = depth + y*dw;
            for(int x=x0; x<=x1; ++x){
                uint16_t z = row[x];
                if(z==0) continue;
                if(minz==0 || z<minz) minz=z;
            }
        }
        float obstacle_m = (minz>0) ? (minz*depth_scale) : 0.f;

        printf("Color: %s", color_name);
        if(maxc>50 && color_dist_m>0.f) printf(" | color-dist: %.3f m @ (%d,%d)", color_dist_m, cx, cy);
        else                            printf(" | color-dist: n/a");
        if(obstacle_m>0.f) printf(" | nearest obstacle: %.3f m\n", obstacle_m);
        else               printf(" | nearest obstacle: n/a\n");

        rs2_release_frame(aligned);
    }

    // Cleanup (not reached in this loop)
    rs2_pipeline_stop(pipe, &e); ck(e);
    rs2_delete_pipeline_profile(prof);
    rs2_delete_frame_queue(align_q);
    rs2_delete_processing_block(align_to_color);
    rs2_delete_config(cfg);
    rs2_delete_pipeline(pipe);
    rs2_delete_device_list(dl);
    rs2_delete_context(ctx);
    return 0;
}
