# Telemetry codegen — implemented in Step 5.
# When telemetry-schema.yaml exists, this module will add a custom command
# that runs tools/codegen/gen_telemetry.py to emit:
#   include/flight/telemetry/packet.hpp
#   include/flight/telemetry/codec.hpp
#   src/flight/telemetry/codec.cpp
#   ground-station/backend/telemetry/decoder.py
