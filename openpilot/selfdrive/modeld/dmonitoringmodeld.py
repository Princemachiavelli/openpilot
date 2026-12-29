#!/usr/bin/env python3
from collections.abc import Callable
import gc
import os
# Run driver monitoring on the lowest Adreno 630 priority ring (MSM & KGSL) so modeld (prio=0) preempts it.
os.environ.setdefault('QCOM_GPU_PRIO', '2')
import base64
from openpilot.selfdrive.modeld.helpers import load_model, model_path
from tinygrad.device import Device
from tinygrad.engine.realize import run_linear
from tinygrad.tensor import Tensor
import time
import pickle
import numpy as np

from openpilot.cereal import messaging
from openpilot.cereal.messaging import PubMaster, SubMaster
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient, VisionBuf
from openpilot.common.swaglog import cloudlog
from openpilot.common.realtime import config_realtime_process
from openpilot.common.transformations.model import dmonitoringmodel_intrinsics
from openpilot.common.transformations.camera import _ar_ox_fisheye, _os_fisheye
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.selfdrive.modeld.parse_model_outputs import sigmoid, safe_exp
from openpilot.selfdrive.modeld.dmabuf_qcom import import_qcom_dmabuf_tensor, supports_qcom_dmabuf
from openpilot.selfdrive.modeld.gpu_tdma import ModelGpuTdma

SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')
DM_FRAME_DECIMATE = max(1, int(os.getenv('DM_FRAME_DECIMATE', '5')))
DM_PHASE_LOCK = os.getenv('NIXPILOT_DM_PHASE_LOCK') == '1'
DM_GPU_CHUNKED = os.getenv('NIXPILOT_DM_GPU_CHUNKED') == '1'
DM_TDMA_FRESH_S = max(0.0, float(os.getenv('NIXPILOT_DM_TDMA_FRESH_MS', '2.0')) / 1000.0)


def compile_copy(tensor: Tensor):
  fn, externs = Tensor.export(tensor)
  linked = Tensor.link(Tensor.compile(fn), externs)

  def copy():
    run_linear(linked, input_uops=externs, jit=True)
    return tensor
  return copy


class ModelState:
  inputs: dict[str, np.ndarray]
  output: np.ndarray

  def __init__(self, cam_w: int, cam_h: int):
    fused_name = f'dm_fused_{cam_w}x{cam_h}'
    p1_name = f'{fused_name}_p1'
    p2_name = f'{fused_name}_p2'
    disable_fused = os.getenv('DMONITORING_DISABLE_FUSED') == '1'
    self.chunked = (not disable_fused) and DM_GPU_CHUNKED and model_path(p1_name).is_file() and model_path(p2_name).is_file()
    if DM_GPU_CHUNKED and not self.chunked:
      cloudlog.warning(f"dmonitoringmodeld: NIXPILOT_DM_GPU_CHUNKED=1 requested but {p1_name}/{p2_name} missing; falling back")
    self.fused = self.chunked or ((not disable_fused) and model_path(fused_name).is_file())
    if self.chunked:
      jits_p1 = load_model(p1_name)
      jits = load_model(p2_name)
      self.DEV = jits_p1['input_specs']['input_frame'][2]
      self.p1_run = jits_p1['run']
      self.p2_run = jits['run']
      self._mid_outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize()
                           for name, (shape, dtype, device) in jits_p1['output_specs'].items()}
    elif self.fused:
      jits = load_model(fused_name)
      self.DEV = jits['input_specs']['input_frame'][2]
      self.p1_run = self.p2_run = None
      self._mid_outputs = {}
    else:
      jits = load_model('dmonitoring_model')
      self.DEV = jits['input_specs']['input_img'][2]
      self.p1_run = self.p2_run = None
      self._mid_outputs = {}
    self.input_shapes = jits['metadata']['input_shapes']
    self.output_slices = pickle.loads(base64.b64decode(jits['metadata']['metadata']['output_slices']))

    self.numpy_inputs = {
      'calib': np.zeros(self.input_shapes['calib'], dtype=np.float32),
    }

    self.warp_inputs_np = {'transform': np.zeros((3,3), dtype=np.float32)}
    self.warp_inputs = {k: Tensor(v, device='NPY') for k,v in self.warp_inputs_np.items()}
    self.frame_buf_params = get_nv12_info(cam_w, cam_h)
    self.tensor_inputs = {k: Tensor(v, device=self.DEV).realize() for k,v in self.numpy_inputs.items()}
    self.calib_host = Tensor(self.numpy_inputs['calib'], device='NPY')._buffer()
    self._calib_dirty = True
    self._blob_cache: dict = {}
    self._supports_from_blob = hasattr(getattr(Device[self.DEV], 'iface', None), 'map')
    self._supports_dmabuf = supports_qcom_dmabuf(self.DEV)
    if self._supports_from_blob or self._supports_dmabuf:
      self._staging_frame = None
      self._staging_frame_np = None
      self._staging_frame_host = None
    else:
      self._staging_frame_np = np.zeros(self.frame_buf_params[3], dtype=np.uint8)
      self._staging_frame_host = Tensor(self._staging_frame_np, device='NPY')._buffer()
      self._staging_frame = Tensor(self._staging_frame_np, device=self.DEV).realize()
    self.model_run = None if self.chunked else jits['run']
    self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize() for name, (shape, dtype, device) in jits['output_specs'].items()}
    out_tensor = self.outputs['outputs']
    if not SEND_RAW_PRED:
      used_stop = max(v.stop for k, v in self.output_slices.items() if k != 'features')
      out_tensor = out_tensor[:, :used_stop]
    self.copy_outputs = compile_copy(out_tensor.to('CPU'))
    self.image_warp = None if self.fused else load_model(f'dm_warp_{cam_w}x{cam_h}')['run']
    if self.chunked:
      cloudlog.warning(f"dmonitoringmodeld using 2-chunk fused warp+model ({p1_name} + {p2_name}, dmabuf={self._supports_dmabuf}, from_blob={self._supports_from_blob})")
    elif self.fused:
      cloudlog.warning(f"dmonitoringmodeld using fused warp+model ({fused_name}, dmabuf={self._supports_dmabuf}, from_blob={self._supports_from_blob})")

  def run(
    self,
    buf: VisionBuf,
    calib: np.ndarray,
    transform: np.ndarray,
    calib_updated: bool = True,
    between_chunks_cb: Callable[[], None] | None = None,
  ) -> tuple[np.ndarray, float]:
    t1 = time.perf_counter()

    fd = getattr(buf, 'fd', -1)
    if self._supports_dmabuf and fd is not None and fd >= 0:
      idx = getattr(buf, 'idx', None)
      cache_key = (idx, fd)
      frame_tensor = self._blob_cache.get(cache_key)
      if frame_tensor is None:
        if len(self._blob_cache) >= 64:
          self._blob_cache.clear()
        frame_tensor = import_qcom_dmabuf_tensor(self.DEV, buf, self.frame_buf_params[3])
        self._blob_cache[cache_key] = frame_tensor
    elif not self._supports_from_blob:
      if self._staging_frame is None or self._staging_frame_np is None or self._staging_frame_host is None:
        self._staging_frame_np = np.zeros(self.frame_buf_params[3], dtype=np.uint8)
        self._staging_frame_host = Tensor(self._staging_frame_np, device='NPY')._buffer()
        self._staging_frame = Tensor(self._staging_frame_np, device=self.DEV).realize()
      np.copyto(self._staging_frame_np, np.frombuffer(buf.data, dtype=np.uint8, count=self.frame_buf_params[3]))
      self._staging_frame._buffer().copy_from(self._staging_frame_host)
      frame_tensor = self._staging_frame
    else:
      ptr = np.frombuffer(buf.data, dtype=np.uint8).ctypes.data
      # There is a ringbuffer of imgs, just cache tensors pointing to all of them
      if ptr not in self._blob_cache:
        if len(self._blob_cache) >= 64:
          self._blob_cache.clear()
        self._blob_cache[ptr] = Tensor.from_blob(ptr, (self.frame_buf_params[3],), dtype='uint8', device=self.DEV)
      frame_tensor = self._blob_cache[ptr]

    if self.chunked:
      assert self.p1_run is not None and self.p2_run is not None
      self.p1_run(output_buffers=self._mid_outputs, input_frame=frame_tensor)
      Device[self.DEV].synchronize()
      gpu_t = time.perf_counter() - t1
      if between_chunks_cb is not None:
        between_chunks_cb()
      t_p2 = time.perf_counter()
      if calib_updated or self._calib_dirty:
        self.numpy_inputs['calib'][0,:] = calib
        self.tensor_inputs['calib']._buffer().copy_from(self.calib_host)
        self._calib_dirty = False
      self.p2_run(output_buffers=self.outputs, mid=self._mid_outputs['mid'], **self.tensor_inputs)
      output = self.copy_outputs().numpy().astype(np.float32).reshape(-1)
      gpu_t += time.perf_counter() - t_p2
      return output, gpu_t

    if calib_updated or self._calib_dirty:
      self.numpy_inputs['calib'][0,:] = calib
      self.tensor_inputs['calib']._buffer().copy_from(self.calib_host)
      self._calib_dirty = False
    if self.fused:
      self.tensor_inputs['input_frame'] = frame_tensor
    else:
      self.warp_inputs_np['transform'][:] = transform[:]
      self.tensor_inputs['input_img'] = self.image_warp(input_frame=frame_tensor, M_inv=self.warp_inputs['transform'])

    self.model_run(output_buffers=self.outputs, **self.tensor_inputs)
    output = self.copy_outputs().numpy().astype(np.float32).reshape(-1)

    t2 = time.perf_counter()
    return output, t2 - t1

def slice_outputs(model_outputs, output_slices):
  return  {k: model_outputs[np.newaxis, v] for k,v in output_slices.items()}

def parse_model_output(model_output):
  parsed = {}
  parsed['wheel_on_right'] = sigmoid(model_output['wheel_on_right'])
  for ds_suffix in ['lhd', 'rhd']:
    face_descs = model_output[f'face_descs_{ds_suffix}']
    parsed[f'face_descs_{ds_suffix}'] = face_descs[:, :-6]
    parsed[f'face_descs_{ds_suffix}_std'] = safe_exp(face_descs[:, -6:])
    for key in ['face_prob', 'left_eye_prob', 'right_eye_prob','left_blink_prob', 'right_blink_prob', 'sunglasses_prob', 'using_phone_prob', 'sleep_prob']:
      parsed[f'{key}_{ds_suffix}'] = sigmoid(model_output[f'{key}_{ds_suffix}'])
  return parsed

def fill_driver_data(msg, model_output, ds_suffix):
  msg.faceOrientation = model_output[f'face_descs_{ds_suffix}'][0, :3].tolist()
  msg.faceOrientationStd = model_output[f'face_descs_{ds_suffix}_std'][0, :3].tolist()
  msg.facePosition = model_output[f'face_descs_{ds_suffix}'][0, 3:5].tolist()
  msg.facePositionStd = model_output[f'face_descs_{ds_suffix}_std'][0, 3:5].tolist()
  msg.faceProb = model_output[f'face_prob_{ds_suffix}'][0, 0].item()
  msg.leftEyeProb = model_output[f'left_eye_prob_{ds_suffix}'][0, 0].item()
  msg.rightEyeProb = model_output[f'right_eye_prob_{ds_suffix}'][0, 0].item()
  msg.leftBlinkProb = model_output[f'left_blink_prob_{ds_suffix}'][0, 0].item()
  msg.rightBlinkProb = model_output[f'right_blink_prob_{ds_suffix}'][0, 0].item()
  msg.sunglassesProb = model_output[f'sunglasses_prob_{ds_suffix}'][0, 0].item()
  msg.phoneProb = model_output[f'using_phone_prob_{ds_suffix}'][0, 0].item()
  msg.sleepProb = model_output[f'sleep_prob_{ds_suffix}'][0, 0].item()

def get_driverstate_packet(model_output, frame_id: int, location_ts: int, exec_time: float, gpu_exec_time: float):
  msg = messaging.new_message('driverStateV2', valid=True)
  ds = msg.driverStateV2
  ds.frameId = frame_id
  ds.modelExecutionTime = exec_time
  ds.gpuExecutionTime = gpu_exec_time
  ds.rawPredictions = model_output['raw_pred']
  ds.wheelOnRightProb = model_output['wheel_on_right'][0, 0].item()
  fill_driver_data(ds.leftDriverData, model_output, 'lhd')
  fill_driver_data(ds.rightDriverData, model_output, 'rhd')
  return msg


def main():
  # Keep dmonitoringmodeld off Gold Core 7 and Silver IRQ cores 0-1 (CFS on Silver 2-3)
  config_realtime_process([2, 3], 0)
  gc.disable()

  cloudlog.warning("connecting to cabin stream")
  vipc_client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_CABIN, True)
  while not vipc_client.connect(False):
    time.sleep(0.1)
  assert vipc_client.is_connected()
  cam_w, cam_h = vipc_client.width, vipc_client.height
  assert cam_w is not None and cam_h is not None
  cloudlog.warning(f"connected with buffer size: {vipc_client.buffer_len}")

  model = ModelState(cam_w, cam_h)
  cloudlog.warning("models loaded, dmonitoringmodeld starting")

  tdma = ModelGpuTdma.open_default() if (DM_PHASE_LOCK or DM_GPU_CHUNKED) else None
  if tdma is not None:
    cloudlog.warning(f"dmonitoringmodeld GPU TDMA enabled (shm={tdma.path}, fresh_ms={DM_TDMA_FRESH_S * 1000.0:.1f}, chunked={model.chunked})")
  sm = SubMaster(["extrinsicsCalibration"])
  pm = PubMaster(["driverStateV2"])

  calib = np.zeros(model.numpy_inputs['calib'].size, dtype=np.float32)
  model_transform = None
  recv_count = 0

  while True:
    buf = vipc_client.recv()
    if buf is None:
      continue

    recv_count += 1
    if DM_FRAME_DECIMATE > 1 and (recv_count % DM_FRAME_DECIMATE) != 0:
      continue

    if model_transform is None:
      cam = _os_fisheye if buf.width == _os_fisheye.width else _ar_ox_fisheye
      model_transform = np.linalg.inv(np.dot(dmonitoringmodel_intrinsics, np.linalg.inv(cam.intrinsics))).astype(np.float32)

    sm.update(0)
    calib_updated = bool(sm.updated["extrinsicsCalibration"])
    if calib_updated:
      calib[:] = np.array(sm["extrinsicsCalibration"].rpyCalib)

    if tdma is not None:
      tdma.wait_for_idle_window(fresh_window_s=DM_TDMA_FRESH_S)
    between_chunks_cb = (
      (lambda: tdma.wait_for_idle_window(fresh_window_s=DM_TDMA_FRESH_S, require_next_edge=True))
      if (model.chunked and tdma is not None)
      else None
    )
    t1 = time.perf_counter()
    model_output, gpu_execution_time = model.run(buf, calib, model_transform, calib_updated=calib_updated, between_chunks_cb=between_chunks_cb)
    t2 = time.perf_counter()
    raw_pred = model_output.tobytes() if SEND_RAW_PRED else b''
    model_output = slice_outputs(model_output, model.output_slices)
    model_output = parse_model_output(model_output)
    model_output['raw_pred'] = raw_pred
    msg = get_driverstate_packet(model_output, vipc_client.frame_id, vipc_client.timestamp_sof, t2 - t1, gpu_execution_time)
    pm.send("driverStateV2", msg)


if __name__ == "__main__":
  try:
    main()
  except KeyboardInterrupt:
    cloudlog.warning("got SIGINT")
