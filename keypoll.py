"""Keyboard polling for fly.m via the Win32 API.

Called from MATLAB through py.importlib (see phase [3] in fly.m). This
module deliberately uses no Java and no compiled code: ctypes talks to
user32.dll directly, so it needs only the Python interpreter that MATLAB
already bundles.

WHY POLLING INSTEAD OF KEY EVENTS?
  MATLAB can only deliver key events to a window that has keyboard focus
  (figure WindowKeyPressFcn), and MATLAB's Java layer cannot implement
  key-listener interfaces from classdef. GetAsyncKeyState reads the
  PHYSICAL key state instead, so it works regardless of which window has
  focus -- Mechanics Explorer, the Simulink canvas, or even another
  application. fly.m polls these functions in a loop every 0.03 s.

CAVEATS
  - System-wide: keys register even while typing in other applications.
  - A tap shorter than one poll tick (< 0.03 s) can be missed, because
    only the "currently down" bit is reliable (the "pressed since last
    call" bit is shared system-wide and consumed by other programs).

USAGE FROM MATLAB
    keypoll = py.importlib.import_module('keypoll');
    down = logical(keypoll.key_down(int32(87)));   % is W held?
"""
import ctypes

# user32.dll ships with Windows; ctypes loads it on first attribute access
_user32 = ctypes.windll.user32

# Win32 virtual-key codes used by fly.m (must match the vk* constants in
# fly.m's configuration section; full list: VK_* in the Microsoft docs)
VK_UP = 0x26      # arrow up    -> climb
VK_DOWN = 0x28    # arrow down  -> descend
VK_W = 0x57       # W           -> pitch nose-down
VK_A = 0x41       # A           -> roll left
VK_S = 0x53       # S           -> pitch nose-up
VK_D = 0x44       # D           -> roll right
VK_ESCAPE = 0x1B  # Esc         -> stop the flight
VK_Q = 0x51       # Q           -> turn left
VK_E = 0x45       # E           -> turn right
VK_SHIFT = 0x10   # Shift       -> sport mode (hold)


def key_down(vk: int) -> bool:
    """True while the physical key with virtual-key code vk is held down.

    GetAsyncKeyState returns a SHORT whose high bit (0x8000) is set while
    the key is physically down, no matter which window has focus. Masking
    with 0x8000 ignores the unreliable low bit (see CAVEATS above).
    """
    return bool(_user32.GetAsyncKeyState(vk) & 0x8000)


def keys_down(vks) -> int:
    """Bitmask of which keys in the list vks are held: bit i set = vks[i] down.

    fly.m calls this ONCE per tick for all its keys (one MATLAB->Python
    round trip instead of one per key), which keeps the loop fast.
    """
    mask = 0
    for i, vk in enumerate(vks):
        if _user32.GetAsyncKeyState(int(vk)) & 0x8000:
            mask |= 1 << i
    return mask
