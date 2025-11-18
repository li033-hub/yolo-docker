FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    git \
    build-essential \
    wget \
    && rm -rf /var/lib/apt/lists/*

RUN git clone https://github.com/pjreddie/darknet.git
WORKDIR /darknet
RUN sed -i 's/GPU=1/GPU=0/' Makefile
RUN sed -i 's/CUDNN=1/CUDNN=0/' Makefile
RUN sed -i 's/OPENCV=1/OPENCV=0/' Makefile
RUN make

RUN wget https://pjreddie.com/media/files/yolov3.weights

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
