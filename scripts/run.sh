#!/bin/bash

trap : SIGINT
build/VisionSystem "$@"
trap - SIGINT
build/TurnOffLEDs
