#!/bin/usr/bash

if [[ "$1" == "models" ]]; then
  echo "INFO: Listing models"
  curl -fsS \
    -H "Authorization: Bearer abhinav" \
    http://192.168.1.161:8000/v1/models
elif [[ "$1" == "chat" ]]; then
  echo "INFO: Chat with qwen"
  
else
  echo "INFO: Listing docs"
  curl -fsS \
    -H "Authorization: Bearer abhinav" \
    http://192.168.1.161:8000/docs
fi