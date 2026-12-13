# Imagen reproducible: ROS 2 Jazzy + dependencias (rosdep) + workspace compilado.
#   docker build -t fuga .
#   docker run --rm fuga colcon test-result --verbose            (tests de la imagen)
#   docker run --rm -v $PWD/docs/benchmark:/out fuga \
#       ros2 run fuga_bringup benchmark.py --out /out/races.csv  (benchmark sin GUI)
FROM ros:jazzy

SHELL ["/bin/bash", "-c"]
WORKDIR /ws

# Primero solo los package.xml: si no cambian las dependencias, esta capa se reutiliza
COPY tools/maze_gen/package.xml tools/maze_gen/package.xml
COPY src/fuga_agents/package.xml src/fuga_agents/package.xml
COPY src/fuga_bringup/package.xml src/fuga_bringup/package.xml
COPY src/fuga_cpp_navigate_to_pose/package.xml src/fuga_cpp_navigate_to_pose/package.xml
COPY src/fuga_description/package.xml src/fuga_description/package.xml
COPY src/fuga_eval/package.xml src/fuga_eval/package.xml
COPY src/fuga_interfaces/package.xml src/fuga_interfaces/package.xml
COPY src/fuga_nav/package.xml src/fuga_nav/package.xml
COPY src/fuga_perception/package.xml src/fuga_perception/package.xml
COPY src/fuga_py_navigate_to_pose/package.xml src/fuga_py_navigate_to_pose/package.xml
COPY src/fuga_slam/package.xml src/fuga_slam/package.xml
COPY src/maze_gen/package.xml src/maze_gen/package.xml
RUN apt-get update \
    && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths src tools/maze_gen --ignore-src -y --rosdistro jazzy \
    && rm -rf /var/lib/apt/lists/*

COPY . .
RUN source /opt/ros/jazzy/setup.bash \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && colcon test && colcon test-result --verbose

RUN echo 'source /ws/install/setup.bash' >> /root/.bashrc
ENTRYPOINT ["/bin/bash", "-c", "source /ws/install/setup.bash && exec \"$@\"", "--"]
CMD ["bash"]
