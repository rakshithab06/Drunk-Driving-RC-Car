LASTNAME=RodriguezMalak
FIRSTNAME=Carlos
HW=3

RUNOPTIONS=

CC=gcc
# O0 Wall
CFLAGS= -g -I.
# To add libraries, add "-l <libname>", lm lrt for multiple repeat prior for each lib.
LIBS = -lpigpio -lpthread
DEPS = 
OBJS = followLine.o
PROGS = followLine


all: $(PROGS)


%.o: %.c $(DEPS)
	$(CC) -c -o $@ $< $(CFLAGS)

followLine: $(OBJS)
	$(CC) -o $@ $^ $(CFLAGS) $(LIBS)

clean:
	rm -f *.o $(PROGS)

run-pigpio: followLine
	sudo ./followLine $(RUNOPTIONS)
