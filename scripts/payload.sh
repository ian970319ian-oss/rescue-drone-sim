#!/bin/bash
# 用法：bash ~/payload.sh release | grab | state
case "$1" in
  release) gz topic -t /payload/release -m gz.msgs.Empty -p 'unused: true' ;;
  grab)    gz topic -t /payload/grab    -m gz.msgs.Empty -p 'unused: true' ;;
  state)   gz topic -e -t /payload/state ;;
  *) echo "用法：bash ~/payload.sh release | grab | state" ;;
esac
