#pragma once
#include <stdint.h>

struct UvcFrameState {
  volatile uint8_t publishedIndex;
  volatile uint8_t streamingIndex;
  volatile bool streamingLocked;
};

static inline int8_t uvcFrameWritableIndex(const UvcFrameState *state) {
  uint8_t candidate = (uint8_t)(state->publishedIndex ^ 1U);
  if (state->streamingLocked && candidate == state->streamingIndex) return -1;
  return (int8_t)candidate;
}

static inline uint8_t uvcFrameBegin(UvcFrameState *state) {
  state->streamingIndex = state->publishedIndex;
  state->streamingLocked = true;
  return state->streamingIndex;
}

static inline void uvcFrameEnd(UvcFrameState *state) {
  state->streamingLocked = false;
}

static inline void uvcFramePublish(UvcFrameState *state, uint8_t index) {
  state->publishedIndex = index;
}
