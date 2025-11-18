#!/bin/bash
IMAGE_URL=$1
wget -O input.jpg $IMAGE_URL
./darknet detector test cfg/coco.data cfg/yolov3.cfg yolov3.weights input.jpg
