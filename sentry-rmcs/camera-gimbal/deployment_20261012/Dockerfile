FROM polarbear/rmcs-autaim:pre-079a-20261012
SHELL ["/bin/bash", "-c"]
COPY sentry-rmcs/rmcs_ws/src/rmcs_auto_aim_v2/ /ws/src/rmcs_auto_aim_v2/
RUN rm -rf /ws/build/rmcs_auto_aim_v2 && source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && export CC=gcc-14 CXX=g++-14 CMAKE_BUILD_PARALLEL_LEVEL=2 && colcon build --merge-install --packages-select rmcs_auto_aim_v2 --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
LABEL org.polarbear.autoaim.source="079a7fe29966fe467630f0c4ab8c3ed075edaad9" org.polarbear.profile="camera_gimbal"
