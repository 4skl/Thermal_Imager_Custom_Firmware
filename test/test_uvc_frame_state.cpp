#include <assert.h>
#include "uvc_frame_state.h"

int main() {
  UvcFrameState state = {0, 0, false};

  assert(uvcFrameWritableIndex(&state) == 1);
  assert(uvcFrameBegin(&state) == 0);

  uvcFramePublish(&state, 1);
  assert(uvcFrameWritableIndex(&state) == -1);
  uvcFrameEnd(&state);
  assert(uvcFrameBegin(&state) == 1);
  assert(uvcFrameWritableIndex(&state) == 0);

  uvcFrameEnd(&state);
  assert(uvcFrameWritableIndex(&state) == 0);
  return 0;
}
