#!/bin/bash

# scp ./hello.py padowc@4gb.local:/home/padowc

# ssh padowc@4gb.local "python3 ~/hello.py"

rsync -avz --delete . padowc@4gb.local:/home/padowc/arm #&& ssh -t padowc@4gb.local "python ~/testing/python/test.py"