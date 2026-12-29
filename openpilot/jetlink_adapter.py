"""
Copyright (c) 2026-, Zeph Leggett (adapter shape), csouers fork.

This file is part of hondabody_c4 and is licensed under the MIT License.

jetlink on this fork: the adapter jetlink runs over, and the hooks manager,
modeld, hardwared, selfdrived and the UI call.

jetlink (the jetlink_repo submodule) runs the large driving model on an
attached Jetson, Mac or iPhone. Its stock adapter (jetlink.openpilot.stock)
knows stock openpilot's paths, and this fork is upstream-shaped, so Adapter
below is Stock with only what really differs: no MADS (carControl.enabled is
the engaged rule), no sunnypilot model manager (no big-model slot or catalog,
so jetlink runs its default model or the one picked on the server), and a
port cable that counts as a chestnut only while the link is off.

The hooks (jetlink.openpilot.hooks) never raise and answer as if the link were
off when jetlink is not checked out, or speaks another API.

comma's chestnut board is not jetlink's business: modeld, hardwared and the UI
handle it natively, and jetlink keeps the link off while one is fitted.

manager imports this module to build the process list, and runs it as
jetlinkd, the resident gadget owner, which stays at about 10 MB for the whole
drive. So the top level is the standard library only; everything else is
imported where it is used.
"""
from __future__ import annotations

import functools
import os
import threading
from pathlib import Path

# the version of jetlink.openpilot's API this adapter is written to; any other
# is treated as jetlink being absent, with the reason as the offroad alert
API = 4

# the gadget owner, as manager names the process and selfdrived lists it
OWNER = 'jetlinkd'

# the Jetlink setting, stored as an index: jetlink.openpilot.MODES, written out
# so the panels build the setting without a jetlink checkout
MODES = ('off', 'usb', 'ios')

_AGNOS = os.path.isfile('/AGNOS')


def _params_dir() -> Path:
  """The params store's directory, by params.cc and hw.h's rule: PARAMS_ROOT,
  else /data/params on a device and $HOME/.comma<OPENPILOT_PREFIX>/params
  elsewhere, then /<OPENPILOT_PREFIX, or d>. Stock.params_dir() without
  jetlink. Per call, so it follows a prefix as Params does; the environment
  only, so it never raises."""
  prefix = os.environ.get('OPENPILOT_PREFIX', '')
  root = os.environ.get('PARAMS_ROOT')
  if root is None:
    root = '/data/params' if _AGNOS else os.environ.get('HOME', '') + '/.comma' + prefix + '/params'
  return Path(root) / os.environ.get('OPENPILOT_PREFIX', 'd')


def link_on() -> bool:
  """Is the Jetlink setting on? As jetlink reads it, a file, so that a jetlink
  this build cannot use tells only someone who turned the link on."""
  try:
    return 0 < int((_params_dir() / 'JetlinkLink').read_bytes()) < len(MODES)
  except (OSError, ValueError):
    return False


def chestnut_cable() -> bool:
  """A cable on the port, for modeld's chestnut check. A Jetson or an iPhone
  on the port is a cable too, so it counts only while Jetlink is off."""
  from openpilot.common.hardware.usb import cable_connected
  return cable_connected() and not link_on()


class _SafetensorsWarp:
  """jetlink's FrameWarp over a tinygrad safetensors driving warp.

  Mirrors jetlink.openpilot.warp.Warp, but against upstream 1.0's tinygrad API
  (captured UOp src[3] is the return, captures run with jit.run()). The warp
  output is copied to a CPU numpy array in wait() so jetlink can read it with
  a bytes-like frame without QCOM-kernel-specific coherent mappings."""

  def __init__(self, artifact: dict, frame_size: int):
    import ctypes
    import numpy as np
    from tinygrad import Tensor
    from jetlink.openpilot.warp import WARP_INPUT_NAMES

    self._ctypes = ctypes
    jit, specs = artifact['run'], artifact['input_specs']
    frames_shape, _, _ = specs['input_frame']
    tfm_shape, _, _ = specs['M_inv']
    self._frame_size = frames_shape[1]
    if self._frame_size > frame_size:
      raise RuntimeError(f"the warp reads {self._frame_size} bytes a frame, past a {frame_size} byte camera buffer")
    self._device = jit.captured.src[3].base.device
    self._tensors = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize()
                     for name, (shape, dtype, device) in specs.items()}
    self._names = tuple(WARP_INPUT_NAMES)
    for _ in range(2):
      jit(**self._tensors)
    self._jit = jit
    self._inputs = [self._tensors[name].uop.base for name in self._names]
    self._frames = np.frombuffer(self._view('input_frame'), dtype=np.uint8).reshape(frames_shape)
    self._at = [self._frames[i].ctypes.data for i in range(2)]
    self._tfm = np.frombuffer(self._view('M_inv'), dtype=np.float32).reshape(tfm_shape)
    self._ret = None
    self.output = None

  def _view(self, name: str):
    return self._tensors[name].uop.base.buffer.as_memoryview(allow_zero_copy=True)

  def start(self, frame: int, big_frame: int, tfm, big_tfm) -> None:
    self._ctypes.memmove(self._at[0], frame, self._frame_size)
    self._ctypes.memmove(self._at[1], big_frame, self._frame_size)
    self._tfm[0] = tfm
    self._tfm[1] = big_tfm
    self._ret = self._jit.run(self._inputs, {})

  def wait(self) -> None:
    if self._ret is not None:
      self.output = self._ret.numpy()
      self._ret = None


@functools.cache
def _adapter_class():
  from jetlink.openpilot.interface import Keys
  from jetlink.openpilot.stock import Stock

  class Adapter(Stock):
    """jetlink.openpilot.interface.Openpilot over this fork: stock openpilot but
    for what follows."""
    KEYS = Keys(link='JetlinkLink', offroad='IsOffroad', progress='JetlinkProgress', spec='JetlinkSpec',
                charge_phone='JetlinkChargePhone')
    # upstream 1.0 compiles the driving warp as a tinygrad safetensors artifact
    # (SConscript compile_warp -> .safetensors); jetlink's stock path/pickle
    # loader predates that
    WARP_NAME = 'driving_warp_{cam_w}x{cam_h}_tinygrad.safetensors'

    def model_warp(self, small, cam_w: int, cam_h: int, model_w: int, model_h: int):
      # Upstream 1.0's tinygrad moved the JIT's output from captured.ret to
      # captured.src[3] and runs captures with jit.run(), so jetlink's pickled
      # Warp class no longer constructs. Load the safetensors artifact through
      # modeld's helper and expose the frame-warp protocol jetlink expects.
      from openpilot.selfdrive.modeld.helpers import load_model
      from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
      warp = load_model(f'driving_warp_{cam_w}x{cam_h}', False)
      return _SafetensorsWarp(warp, get_nv12_info(cam_w, cam_h)[3])

    def chestnut_present(self) -> bool:
      # modeld's own test, the one it runs the big model on: a chestnut whose
      # firmware names itself. The owner's port walk is wider (CHESTNUT_IDS,
      # running or in its ROM), so it never holds a chestnut as a host
      from openpilot.selfdrive.modeld.helpers import chestnut_present
      return chestnut_present()

    def engaged(self, sm) -> bool:
      # selfdrived's enabled, as controlsd republishes it on carControl. This
      # fork has no lateral-only mode
      return bool(sm['carControl'].enabled)

    def in_control(self) -> bool:
      # Stock's rule is in control unless every IN_CONTROL_SERVICES is alive and
      # valid, and carState is one of them. With ignition forced on a bench there
      # is no car, so card never publishes carState and the large model would
      # wait for a swap window that never opens ('re-engage to switch'). The file
      # says this bench has nothing steering or able to; stock's rule otherwise.
      if os.path.exists('/data/bench_mode'):
        return False
      return super().in_control()

  return Adapter


def adapter():
  """The adapter, for jetlink's entry points that run as their own process:
  the provisioning run."""
  return _adapter_class()()


def owner_config():
  """What jetlinkd needs: data only, so the owner imports nothing heavy."""
  return _adapter_class().owner_config()


def main() -> None:
  """jetlinkd: hold the USB gadget until manager stops this process."""
  # The gadget's read wakes are what the comma's whole-frame time waits on, and
  # jetlinkd sits at nice 0 while modeld runs SCHED_FIFO 54 — so any other work
  # on the box can put the USB I/O behind it. -10 keeps it ahead of ordinary
  # processes and still below every realtime one. Not realtime itself: this is
  # Python, and a stuck loop at FIFO would starve the box.
  try:
    os.nice(-10)
  except OSError:
    pass
  _adapter_class().main()


# -- the hooks ----------------------------------------------------------------

# this process's hooks, made on first use and kept, the link off included:
# Python does not cache a failed import. One per process, so that prepare() and
# attach() reach the same jetlink
_hooks = None
_making = threading.Lock()


def hooks():
  """jetlink.openpilot.hooks.Hooks over this adapter, or the link off."""
  global _hooks
  with _making:
    if _hooks is None:
      _hooks = _guard()
    return _hooks


def _guard():
  # inside a function, so a jetlink that fails to import lands here too
  try:
    import jetlink
    if getattr(jetlink, '__file__', None) is None:
      return _Off()   # an empty jetlink_repo, which Python takes for a namespace package
    from jetlink.openpilot.hooks import Hooks
  except ModuleNotFoundError as e:
    if e.name == 'jetlink':
      return _Off()   # no checkout: the link does not exist on this device
    if (e.name or '').startswith('jetlink.'):
      return _unusable("jetlink package too old for this build", e)
    return _unusable(f"jetlink failed to load: {e}", e)
  except Exception as e:
    return _unusable(f"jetlink failed to load: {type(e).__name__}: {e}", e)
  try:
    return Hooks(API, adapter, link_on=link_on, log=_cloudlog)
  except Exception as e:
    return _unusable(str(e), e)   # another API, which it names


def _cloudlog():
  from openpilot.common.swaglog import cloudlog
  return cloudlog


def _unusable(why: str, error: Exception) -> '_Off':
  try:
    _cloudlog().error("jetlink: %s", why, exc_info=error)
  except Exception:
    pass
  return _Off(why)


class _Off:
  """Every hook with the link off; reason() says why, to someone who turned
  the link on. The fork's own: jetlink's Off cannot answer for a jetlink that
  is missing or too old to have it, and one answer for every case keeps them
  alike."""
  # by hook; a callable is handed the hook's arguments. A wanted power-off goes
  # ahead: no jetlink must keep a comma on to drain the car's battery
  ANSWERS = {'should_run': False, 'status': None, 'prepare': False, 'attach': lambda model, *_: model,
             'handed_over': False, 'state': 'none', 'runtime': None,
             'shutdown_step': lambda wanted, reason='': wanted,
             'model_state': None, 'should_extend_catalog': False, 'extend_catalog': lambda catalog: catalog,
             'swap_events': None}

  def __init__(self, why: str = ''):
    self.why = why

  def reason(self) -> str | None:
    return self.why if self.why and link_on() else None

  def __getattr__(self, name: str):
    if name not in self.ANSWERS:
      raise AttributeError(name)
    answer = self.ANSWERS[name]
    return answer if callable(answer) else lambda *args: answer


def _hook(name: str):
  def call(*args):
    return getattr(hooks(), name)(*args)
  call.__name__ = call.__qualname__ = name
  return call


# the hooks by the names the hook lines call, each this process's hooks() at the
# call: jetlink.openpilot.hooks says what each does and answers
HOOK_NAMES = (*_Off.ANSWERS, 'reason')
(should_run, status, prepare, attach, handed_over, state, runtime, shutdown_step, model_state,
 should_extend_catalog, extend_catalog, swap_events, reason) = map(_hook, HOOK_NAMES)
