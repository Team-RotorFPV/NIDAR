import { useCallback, useEffect, useRef, useState } from 'react';

const POLL_MS = 500;
const TIMEOUT_MS = 1500;

export const BEFORE_START = ['Setup', 'Planned', 'Uploaded', 'Ready'];

/** The newest state of the GCS, and the buttons. `lost` is true while the GCS does not answer. */
export function useGcs() {
  const [snap, setSnap] = useState(null);
  const [lost, setLost] = useState(false);
  const [error, setError] = useState('');

  const poll = useCallback(async () => {
    try {
      const answer = await fetch('/api/state', { signal: AbortSignal.timeout(TIMEOUT_MS) });
      if (!answer.ok) throw new Error(answer.statusText);
      setSnap(await answer.json());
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

/** How sure we are and where the kit is, in words. */
export function survivorText(s, startedAt) {
  if (s.kit) return `Kit delivered ${minutes(s.delivered_at - startedAt)}`;
  if (s.job === 'Active') return 'X8 is flying there';
  if (s.job === 'Queued') return 'Next for the X8';
  if (s.job === 'Unknown') return 'Asking the X8 what happened';
  if (s.job === 'NotFound') return 'X8 found nobody here';
  if (s.status === 'New') return 'Checking the picture';
  if (s.status === 'Doubtful') return 'Laptop sees nobody in the picture';
  return 'Waiting for a kit';
}

export const survivorLook = (s) => (s.kit ? 'done' : s.status === 'Confirmed' ? 'sure' : 'unsure');
