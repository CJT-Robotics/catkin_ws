#! /bin/bash

ffplay -loglevel debug \
-fflags nobuffer+discardcorrupt \
-flags low_delay \
-framedrop \
-strict experimental \
-probesize 32 \
-analyzeduration 0 \
-sync video \
"udp://0.0.0.0:5000?fifo_size=1000000&overrun_nonfatal=1"
