# !/bin/bash 
# 코어 덤프가 생성될 수 있도록 크기 제한을 해제하는 것입니다.
ulimit -c unlimited

export XDG_RUNTIME_DIR=/run 
export WAYLAND_DISPLAY=wayland-1 
./app_dashboard