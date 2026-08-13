FROM tiryoh/ros2-desktop-vnc:humble

# mcap storage plugin isn't in the base image; needed to read/play any .mcap bag
# (ros2 bag info/play otherwise only lists sqlite3 as a valid storage id).
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*
