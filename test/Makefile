CC		= gcc
CPP	= g++
LD		= g++
CP		= cp
CFLAGS    = -std=c99 -ggdb -I../include -I../libopeninv/include
CPPFLAGS    = -ggdb -I../include -I../libopeninv/include
LDFLAGS     = -g
BINARY		= test_vcu
OBJS		= test_main.o my_string.o params.o throttle.o test_throttle.o \
		  vag_e2e.o test_vag_e2e.o vag_frames.o test_vag_frames.o \
		  vag_vehiclesim.o test_vag_sim.o vag_hvcoord.o vag_mqbevo.o \
		  test_vag_hvcoord.o
VPATH = ../src ../src/vag ../libopeninv/src

all: $(BINARY)

$(BINARY): $(OBJS)
	$(LD) $(LDFLAGS) -o $(BINARY) $(OBJS)

%.o: ../%.cpp
	$(CPP) $(CPPFLAGS) -o $@ -c $<

%.o: ../%.c
	$(CC) $(CFLAGS) -o $@ -c $<

clean:
	rm -f $(OBJS) $(BINARY)
