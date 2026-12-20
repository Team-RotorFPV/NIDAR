import { useEffect, useId, useRef, useState } from 'react';

const HIT_PAD = 8;

/** Flat, zero-effect hold-to-confirm button. Cancels on early release, pointer drift, blur, or hidden tab. */
export default function HoldConfirm({
  children,
  doneLabel = 'Confirmed',
  holdTime = 2000,
  disabled = false,
  onHold,
  className = '',
}) {
  const [holding, setHolding] = useState(false);
  const [done, setDone] = useState(false);
  const btnRef = useRef(null);
  const timerRef = useRef(0);
  const resetRef = useRef(0);
  const activePointer = useRef(null);
  const rectRef = useRef(null);
  const hintId = useId();

  const cancel = () => {
    clearTimeout(timerRef.current);
    activePointer.current = null;
    rectRef.current = null;
    setHolding(false);
  };

  const complete = () => {
    cancel();
    setDone(true);
    onHold?.();
    clearTimeout(resetRef.current);
    resetRef.current = window.setTimeout(() => setDone(false), 1400);
  };

  const begin = (pointerId) => {
    if (disabled || done || holding) return;
    activePointer.current = pointerId;
    rectRef.current = btnRef.current?.getBoundingClientRect() ?? null;
    setHolding(true);
    clearTimeout(timerRef.current);
    timerRef.current = window.setTimeout(complete, holdTime);
  };

  useEffect(() => {
    if (!holding) return undefined;
    const onVisibility = () => { if (document.hidden) cancel(); };
    window.addEventListener('blur', cancel);
    document.addEventListener('visibilitychange', onVisibility);
    return () => {
      window.removeEventListener('blur', cancel);
      document.removeEventListener('visibilitychange', onVisibility);
    };
  }, [holding]);

  useEffect(() => () => {
    clearTimeout(timerRef.current);
    clearTimeout(resetRef.current);
  }, []);

  const handleMove = (e) => {
    if (!holding || e.pointerId !== activePointer.current || !rectRef.current) return;
    const r = rectRef.current;
    if (
      e.clientX < r.left - HIT_PAD || e.clientX > r.right + HIT_PAD ||
      e.clientY < r.top - HIT_PAD || e.clientY > r.bottom + HIT_PAD
    ) cancel();
  };

  return (
    <button
      ref={btnRef}
      type="button"
      disabled={disabled}
      className={`hold-button${holding ? ' is-holding' : ''}${done ? ' is-done' : ''}${className ? ` ${className}` : ''}`}
      style={{ '--hold-ms': `${holdTime}ms` }}
      aria-describedby={hintId}
      aria-live="polite"
      onPointerDown={(e) => {
        if (e.button !== 0 && e.pointerType === 'mouse') return;
        e.currentTarget.setPointerCapture?.(e.pointerId);
        begin(e.pointerId);
      }}
      onPointerMove={handleMove}
      onPointerUp={(e) => { if (e.pointerId === activePointer.current) cancel(); }}
      onPointerCancel={cancel}
      onLostPointerCapture={cancel}
      onPointerLeave={() => { if (activePointer.current === null) return; cancel(); }}
      onBlur={cancel}
      onKeyDown={(e) => {
        if ((e.key === ' ' || e.key === 'Enter') && !e.repeat) {
          e.preventDefault();
          begin('key');
        } else if (e.key === 'Escape') {
          cancel();
        }
      }}
      onKeyUp={(e) => { if (e.key === ' ' || e.key === 'Enter') cancel(); }}
      onContextMenu={(e) => e.preventDefault()}
    >
      <span className="hold-button__fill" aria-hidden="true" />
      <span className="hold-button__text">{done ? doneLabel : children}</span>
      <span id={hintId} className="sr-only">
        Press and hold for {Math.round(holdTime / 100) / 10} seconds to confirm
      </span>
    </button>
  );
}
