# Makefile from ChatGPT

CC := gcc

CFLAGS := -g -Wall -Wextra -I. -O2 -fPIC -D_POSIX_C_SOURCE=200809L -D_DEFAULT_SOURCE

LIBS := -lbcm2835 -lpthread -lm -lrt

SRCS := main.c DEV_Config.c TCS34725.c ColorSensor.c
OBJS := $(SRCS:.c=.o)

LIB_OBJS := ColorSensor.o
LIBNAME := libcolorsensor.a

TARGET := drunkdriving

TEST_SRCS := ColorSensorTest.c
TEST_OBJS := $(TEST_SRCS:.c=.o)
TEST_BIN  := ColorSensorTest

.PHONY: all clean run test run-test

all: $(LIBNAME) $(TARGET)

$(LIBNAME): $(LIB_OBJS)
	ar rcs $@ $^

$(TARGET): $(filter-out ColorSensor.o,$(OBJS)) $(LIBNAME)
	$(CC) $(CFLAGS) -o $@ $^ $(LIBS)

$(TEST_BIN): $(filter-out ColorSensor.o,$(OBJS)) $(LIBNAME) $(TEST_OBJS)
	$(CC) $(CFLAGS) -o $@ $^ $(LIBS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

run: $(TARGET)
	sudo ./$(TARGET)

# Build-only test target
test: $(TEST_BIN)

# Run test (requires sudo)
run-test: test
	sudo ./$(TEST_BIN)

clean:
	rm -f $(OBJS) $(TARGET) $(LIBNAME) $(TEST_OBJS) $(TEST_BIN)