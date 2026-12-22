import { useCallback, useEffect, useRef, useState } from 'react';

const POLL_MS = 500;
const TIMEOUT_MS = 1500;

export const BEFORE_START = ['Setup', 'Planned', 'Uploaded', 'Ready'];

/** The newest state of the GCS, and the buttons. `lost` is true while the GCS does not answer. */
export function useGcs() {
  const [snap, setSnap] = useState(null);
  const [lost, setLost] = useState(false);
  const [error, setError] = useState('');

  // Older, already-running missions have no server-assigned node numbers.
  const legacy = useRef({ start: null, numbers: new Map() });
  const poll = useCallback(async () => {
    try {
      const answer = await fetch('/api/state', { signal: AbortSignal.timeout(TIMEOUT_MS) });
      if (!answer.ok) throw new Error(answer.statusText);
      const state = await answer.json();
      if (legacy.current.start !== state.started_at) {
        legacy.current = { start: state.started_at, numbers: new Map() };
      }
      const numbers = legacy.current.numbers;
      for (const [id, s] of Object.entries(state.survivors)) {
        if (!isConfirmed(s)) {
          delete s.node;
          continue;
        }
        if (!numbers.has(id)) numbers.set(id, s.node ?? numbers.size + 1);
        s.node = numbers.get(id);
      }
      setSnap(state);
      setLost(false);
    } catch {
      setLost(true);
    }
  }, []);

  useEffect(() => {
    let timer;
    let active = true;
    const loop = async () => {
      await poll();
      if (active) timer = setTimeout(loop, POLL_MS);
    };
    loop();
    return () => {
      active = false;
      clearTimeout(timer);
    };
  }, [poll]);

  const act = useCallback(async (action, data = {}) => {
    try {
      const answer = await fetch('/api/action', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action, ...data }),
      });
      const result = await answer.json();
      setError(result.ok ? '' : result.error);
      await poll();
      return result.ok;
    } catch {
      setError('The GCS did not answer, so the button did nothing. Try again.');
      return false;
    }
  }, [poll]);

  return { snap, lost, error, clearError: () => setError(''), act };
}

/** Beeps while `on`. Browsers allow sound only after the first click on the page. */
export function useAlarm(on) {
  const audio = useRef(null);
  useEffect(() => {
    const unlock = () => {
      audio.current ??= new AudioContext();
      audio.current.resume();
    };
    window.addEventListener('pointerdown', unlock);
    return () => window.removeEventListener('pointerdown', unlock);
  }, []);
  useEffect(() => {
    if (!on) return undefined;
    const beep = () => {
      const ctx = audio.current;
      if (!ctx) return;
      const tone = ctx.createOscillator();
      const volume = ctx.createGain();
      tone.type = 'square';
      tone.frequency.setValueAtTime(880, ctx.currentTime);
      tone.frequency.setValueAtTime(660, ctx.currentTime + 0.15);
      volume.gain.value = 0.25;
      tone.connect(volume).connect(ctx.destination);
      tone.start();
      tone.stop(ctx.currentTime + 0.3);
    };
    beep();
    const timer = setInterval(beep, 700);
    return () => clearInterval(timer);
  }, [on]);
}

export const minutes = (seconds) => {
  const s = Math.max(0, Math.floor(seconds));
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
};

export const hectares = (ring) => {
  let sum = 0;
  ring.forEach(([x1, y1], i) => {
    const [x2, y2] = ring[(i + 1) % ring.length];
    sum += x1 * y2 - x2 * y1;
  });
  return Math.abs(sum) / 20000;
};

/** Width in metres of the ground one image of this drone shows. */
export const seenWidth = (drone) => (drone.height_m * drone.camera.width) / drone.camera.focal_px;

export const lastFailure = (s) => ({
  centring_failed: 'Could not centre',
  target_lost: 'Lost sight of person',
  out_of_time: 'Delivery timed out',
  release_failed: 'Kit release failed',
})[s.last_failure];

export const isConfirmed = (s) => s.status === 'Confirmed' || Boolean(s.kit);
export const survivorLabel = (s) => {
  if (isConfirmed(s) && s.node) return `Node ${s.node}`;
  return s.number ? `${s.rejected ? 'Rejected' : 'Unconfirmed'} node ${s.number}` : 'New node';
};

/** "3 confirmed · 2 rejected · 1 unconfirmed", without the zeros. */
export function survivorCounts(survivors) {
  const others = survivors.filter((s) => !isConfirmed(s));
  const rejected = others.filter((s) => s.rejected).length;
  return [[survivors.length - others.length, 'confirmed'], [rejected, 'rejected'], [others.length - rejected, 'unconfirmed']]
    .filter(([n]) => n).map(([n, word]) => `${n} ${word}`).join(' · ');
}

/** How sure we are and where the kit is, in words. */
export function survivorText(s, startedAt) {
  if (s.kit) return `Kit delivered ${minutes(s.delivered_at - startedAt)}`;
  if (s.job === 'Active') return 'X8 is flying there';
  if (s.job === 'Queued') return lastFailure(s) ? `${lastFailure(s)}. Retry queued` : 'Next for the X8';
  if (s.job === 'Unknown') return 'Asking the X8 what happened';
  if (s.job === 'ReleaseFault') return 'Inspect the kit release before retrying the X8';
  if (s.job === 'NotFound') return 'X8 found nobody here';
  if (lastFailure(s)) return lastFailure(s) + '. Waiting for retry';
  if (s.status === 'New') return 'Checking the picture';
  if (s.rejected) return 'The laptop sees no person. The X8 looks here last.';
  if (s.status === 'Doubtful') return 'The laptop could not check it. The X8 looks here last.';
  return 'Waiting for a kit';
}

export const survivorLook = (s) => (s.kit ? 'done' : s.status === 'Confirmed' ? 'sure' : 'unsure');
