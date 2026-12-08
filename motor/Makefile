LASTNAME=RodriguezMalak
FIRSTNAME=Carlos
HW=3

RUNOPTIONS=

CC=gcc
CFLAGS= -g -Wall -O0 -I.
# To add libraries, add "-l <libname>", for multiple repeat prior for each lib.
LIBS = -lpigpio -lrt -lm
DEPS = 
OBJS = i2c.o main.o motor_hat.o encoder.o motor_control.o ../sensors/echoSensor.o
PROGS = assignment3
USELIB = USE_DEV_LIB
CFLAGS += -D $(USELIB)


all: $(PROGS)

sensors/echoSensor.o: ../sensors/echoSensor.c
%.o: %.c $(DEPS)
	$(CC) -c -o $@ $< $(CFLAGS)

assignment3: $(OBJS)
	$(CC) -o $@ $^ $(CFLAGS) $(LIBS)

clean:
	rm -f *.o $(PROGS)

run-pigpio: assignment3
	sudo ./assignment3 $(RUNOPTIONS)
