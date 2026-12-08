#LineSensor Makefile
CC = gcc
CFLAGS = -Wall -g
SRC = LineSensor.c
OBJ = LineSensor.o
TARGET = LineSensor

$(TARGET): $(OBJ)
    $(CC) $(CFLAGS) -o $(TARGET) $(OBJ)

$(OBJ): $(SRC)
    $(CC) $(CFLAGS) -c $(SRC)

clean:
    rm -f $(OBJ) $(TARGET)