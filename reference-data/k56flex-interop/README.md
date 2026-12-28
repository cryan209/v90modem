# Synthetic K56flex cross-implementation priming

`synthetic-lib-52000-priming.g711` is 88,160 bytes of 8 kHz PCMU, generated
locally by libv90modem 0.10.5 in a closed-loop call from v90modem, not a
recording of a telephone call, proprietary firmware, or user traffic.
It begins at Phase 3 and ends after entry into data. Both independently
generated modem endpoints negotiated 52,000 downstream / 28,800 upstream.

SHA-256: 7a5d38a1f2b3b75bb397b33c266bc091ac09c207d90e08d8f446aa600106e932

Run `make k56flex_client_test && ./k56flex_client_test`. Baseline
d3df0ef7 correctly found a parameter record but never passed priming.
The corrected receiver recognizes the alternate sign convention only
when its complete six-frame B1 check succeeds, then delivers 648 frames
(33,696 bits). The existing 7910 capture test remains unchanged.
