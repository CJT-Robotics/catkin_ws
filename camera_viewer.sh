#! /bin/bash

ffplay -loglevel debug \
-fflags nobuffer+discardcorrupt+flush_packets \
-flags low_delay \
-framedrop \
-sync ext \
-probesize 32 \
-analyzeduration 0 \
"udp://0.0.0.0:5000?overrun_nonfatal=1&buffer_size=10485760"
