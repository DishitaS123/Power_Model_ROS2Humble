FROM ros:humble

RUN apt-get update  && apt install -y \
    python3-dev \
    build-essential \
    vim \
    tmux \
    tree \
    python3-pip

RUN mkdir -p /home/power_model/src




