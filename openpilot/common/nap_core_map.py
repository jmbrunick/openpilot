"""Which CPU core each realtime process runs on (3X: cores 0-3 little, 4-7 big and isolated).

Cores 4-7 are isolcpus: only processes pinned there run there. camerad is pinned to core 6 in C++
(system/camerad/main.cc, no realtime priority). Anything realtime on core 6 preempts it, so keep
core 6 to camerad plus card and nothing else.

Dec 4 2026: the 0.11.3 rebase took upstream's plannerd/radard move to core 6 (they left the UI's
core 5) on top of NAP's card on core 6 (Oct 14, dafee4e13: card off the full core 4). With modeld
alive, core 6 carried card 62% + plannerd 13% + radard 2% of realtime load. camerad was starved:
it skipped ~100 frame ids a minute, frames-dropped sat at 50-70% and the car showed
"Camera Frame Rate Low". Core 7 only has modeld (~12%) and dmonitoringmodeld (~6%).
"""

CAMERAD_CORE = 6   # system/camerad/main.cc, pinned in C++, not realtime
CARD_CORE = 6      # FIFO 53, ~62% of a core: moved off core 4 on Oct 14 to give controlsd/selfdrived headroom
PLANNERD_CORE = 7  # FIFO 51, ~13%: behind modeld (FIFO 54), never in camerad's way
RADARD_CORE = 7    # FIFO 51, ~2%
MODELD_CORE = 7    # FIFO 54, set in modeld.py
