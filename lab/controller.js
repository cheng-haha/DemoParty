// This worker has no MuJoCo model, drag events, layout, contacts or outcome signal.
const base = 'https://cdn.jsdelivr.net/pyodide/v0.29.3/full/';
async function load() {
  importScripts(base + 'pyodide.js');
  const py = await loadPyodide({indexURL: base});
  await py.loadPackage(['numpy', 'opencv-python']);
  const file = await fetch('policy.py');
  if (!file.ok) throw Error('Policy unavailable');
  py.FS.writeFile('policy.py', await file.text());
  py.runPython(`
from types import SimpleNamespace
import cv2, numpy as np
from policy import Controller
cv2.setNumThreads(1)

def reset(task):
    global agent
    agent = Controller("intact_" + task)
    return bool(agent.wants_rgb(0))

def step(tick, encoders, pixels):
    q = np.array(encoders.to_py(), dtype=float)
    q.setflags(write=False)
    rgb = None
    if agent.wants_rgb(tick):
        rgb = np.frombuffer(pixels.to_py(), dtype=np.uint8).reshape(960,1280,4)[::-1,:,:3].copy()
        rgb.setflags(write=False)
    cmd = agent(SimpleNamespace(joints=q, rgb=rgb), tick)
    if cmd.shape != (14,) or not np.isfinite(cmd).all():
        raise ValueError("Invalid motor command")
    return [cmd.tolist(), bool(agent.wants_rgb(tick+1)), agent.phase, agent.retries]
`);
  const reset = py.globals.get('reset'), step = py.globals.get('step');
  onmessage = ({data: {task, tick, joints, rgba}}) => {
    try {
      if (task) return postMessage([null, reset(task)]);
      const reply = step(tick, joints, rgba);
      try { postMessage(reply.toJs()); } finally { reply.destroy(); }
    } catch (err) { postMessage({error: String(err)}); }
  };
  postMessage('ready');
}
load().catch(error => postMessage({error: String(error)}));
