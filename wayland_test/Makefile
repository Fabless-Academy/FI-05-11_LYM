
SDK := $(HOME)/apache6-sr-linux_som_micro
TOOLCHAIN := $(SDK)/build-output/buildroot/host/bin

CROSS := $(TOOLCHAIN)/aarch64-buildroot-linux-gnu-

CC := $(CROSS)gcc
CXX := $(CROSS)g++

COMMON := $(SDK)/applications/common
THIRD := $(COMMON)/third_party
OPENGL := $(THIRD)/opengl
FREETYPE := $(THIRD)/freetype
LIBPNG := $(THIRD)/libpng
OPENCV := $(THIRD)/opencv2

INCLUDES := -Iinclude
INCLUDES += -I$(THIRD)/soil/include
INCLUDES += -I$(OPENGL)
INCLUDES += -I$(OPENGL)/include
INCLUDES += -I$(OPENGL)/include/khronos/original
INCLUDES += -I$(SDK)/build-output/buildroot/host/aarch64-buildroot-linux-gnu/sysroot/usr/include
INCLUDES += -I$(FREETYPE)/include

CFLAGS := -O0 -g -Wall -Wextra
CFLAGS += -D_REENTRANT -D_FILE_OFFSET_BITS=64
CFLAGS += -mcpu=cortex-a53+crypto
CFLAGS += $(INCLUDES)

CXXFLAGS := $(CFLAGS) -std=c++11

LDFLAGS := -L$(OPENGL)/lib_arm64
LDFLAGS += -L$(FREETYPE)/lib
LDFLAGS += -L$(LIBPNG)
LDFLAGS += -L$(OPENCV)/lib
LDFLAGS += -L$(SDK)/applications/common/third_party/soil/lib

LDFLAGS += -Wl,-rpath-link,$(OPENGL)/lib_arm64
LDFLAGS += -Wl,-rpath-link,$(FREETYPE)/lib

LIBS := -lwayland-client -lwayland-egl -lwayland-cursor
LIBS += -lEGL -lGLESv2 -lmali
LIBS += -lsoil -lfreetype -lpng16 -lz
LIBS += -ldl -lpthread -lrt -lm

C_SOURCES := src/wayland_egl.c
C_SOURCES += src/nc_opengl_ttf_font.c
C_SOURCES += src/nc_opengl_shader.c

C_OBJECTS := $(C_SOURCES:.c=.o)
CXX_OBJECTS := src/nc_opengl_init.o src/dashboard.o src/optical_flow.o
CXX_OBJECTS += src/road_geometry.o
TARGET := app_dashboard

all: $(TARGET)

$(TARGET): main.o $(C_OBJECTS) $(CXX_OBJECTS)
	$(CXX) $^ -o $@ $(LDFLAGS) $(LIBS)

main.o: main.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

src/%.o: src/%.c
	$(CC) $(CFLAGS) -c $< -o $@

src/nc_opengl_init.o: src/nc_opengl_init.c
	$(CXX) $(CXXFLAGS) -x c++ -c $< -o $@

src/dashboard.o: src/dashboard.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

src/optical_flow.o: src/optical_flow.cpp
	$(CXX) $(CXXFLAGS) -O2 -c $< -o $@

src/road_geometry.o: src/road_geometry.cpp
	$(CXX) $(CXXFLAGS) -O2 -c $< -o $@

clean:
	rm -f main.o $(C_OBJECTS) $(CXX_OBJECTS) $(TARGET)

.PHONY: all clean
