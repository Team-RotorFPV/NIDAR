import { useEffect, useRef, useState } from 'react';

const REDUCED = () =>
  typeof window !== 'undefined' && window.matchMedia?.('(prefers-reduced-motion: reduce)').matches;

/** React Bits — SpotlightCard: pointer-following soft illumination and edge highlight. */
export function SpotlightCard({
  children,
  className = '',
  spotlightColor = 'rgba(110, 176, 255, 0.12)',
  as: Tag = 'div',
  ...props
}) {
  const ref = useRef(null);
  const handleMove = (e) => {
    if (REDUCED() || !ref.current) return;
    const rect = ref.current.getBoundingClientRect();
    ref.current.style.setProperty('--spot-x', `${e.clientX - rect.left}px`);
    ref.current.style.setProperty('--spot-y', `${e.clientY - rect.top}px`);
  };
  return (
    <Tag
      ref={ref}
      className={`rb-spotlight${className ? ` ${className}` : ''}`}
      style={{ '--spot-color': spotlightColor }}
      onPointerMove={handleMove}
      {...props}
    >
      {children}
    </Tag>
  );
}

/** React Bits — CountUp: smooth tabular numeric transition for KPI counters. */
export function CountUp({ value, decimals = 0, duration = 450, className = '' }) {
  const target = Number.isFinite(Number(value)) ? Number(value) : 0;
  const [shown, setShown] = useState(target);
  const fromRef = useRef(target);

  useEffect(() => {
    if (REDUCED() || fromRef.current === target) {
      fromRef.current = target;
      setShown(target);
      return undefined;
    }
    const startVal = fromRef.current;
    const started = performance.now();
    let raf = 0;
    const tick = (now) => {
      const t = Math.min(1, (now - started) / duration);
      const eased = 1 - (1 - t) ** 3;
      const next = startVal + (target - startVal) * eased;
      setShown(next);
      if (t < 1) {
        raf = requestAnimationFrame(tick);
      } else {
        fromRef.current = target;
      }
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, [target, duration]);

  return <span className={`rb-count${className ? ` ${className}` : ''}`}>{shown.toFixed(decimals)}</span>;
}

const GLYPHS = 'ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789#/·';

/** React Bits — DecryptedText: brief tactical character decode when text changes. */
export function DecryptedText({ text, className = '', speed = 22 }) {
  const value = String(text ?? '');
  const [display, setDisplay] = useState(value);

  useEffect(() => {
    if (REDUCED() || !value) {
      setDisplay(value);
      return undefined;
    }
    let frame = 0;
    const total = value.length;
    const timer = window.setInterval(() => {
      frame += 1;
      const resolved = Math.floor((frame / 10) * total);
      if (resolved >= total) {
        setDisplay(value);
        clearInterval(timer);
        return;
      }
      setDisplay(
        value
          .split('')
          .map((ch, idx) =>
            idx < resolved || ch === ' ' ? ch : GLYPHS[(idx * 7 + frame * 3) % GLYPHS.length],
          )
          .join(''),
      );
    }, speed);
    return () => clearInterval(timer);
  }, [value, speed]);

  return <span className={className}>{display}</span>;
}

/** React Bits — ShinyText: subtle metallic light sweep for brand mark and headers. */
export function ShinyText({ children, className = '' }) {
  return <span className={`rb-shiny${className ? ` ${className}` : ''}`}>{children}</span>;
}

/** React Bits — StarBorder: travelling hairline light border for primary safe actions. */
export function StarBorder({ children, active = true, className = '', color = 'rgba(130, 190, 255, 0.85)' }) {
  return (
    <div
      className={`rb-star${active ? ' is-active' : ''}${className ? ` ${className}` : ''}`}
      style={{ '--star-color': color }}
    >
      <div className="rb-star-inner">{children}</div>
    </div>
  );
}

/** React Bits — DotGrid: lightweight 2D canvas tactical dot field with subtle pointer lift. */
export function DotGrid({ className = '', gap = 26, radius = 1.15, proximity = 120 }) {
  const canvasRef = useRef(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return undefined;
    const ctx = canvas.getContext('2d');
    if (!ctx) return undefined;
    const reduced = REDUCED();
    let raf = 0;
    let width = 0;
    let height = 0;
    const pointer = { x: -9999, y: -9999 };

    const draw = () => {
      ctx.clearRect(0, 0, width, height);
      for (let y = gap / 2; y < height; y += gap) {
        for (let x = gap / 2; x < width; x += gap) {
          const dist = Math.hypot(x - pointer.x, y - pointer.y);
          const hot = !reduced && dist < proximity ? 1 - dist / proximity : 0;
          ctx.fillStyle = hot > 0
            ? `rgba(116, 178, 245, ${0.14 + hot * 0.42})`
            : 'rgba(148, 163, 184, 0.14)';
          ctx.beginPath();
          ctx.arc(x, y, radius + hot * 1.15, 0, Math.PI * 2);
          ctx.fill();
        }
      }
    };

    const resize = () => {
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      width = canvas.clientWidth;
      height = canvas.clientHeight;
      canvas.width = Math.max(1, Math.floor(width * dpr));
      canvas.height = Math.max(1, Math.floor(height * dpr));
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      draw();
    };

    const onMove = (e) => {
      if (reduced) return;
      const rect = canvas.getBoundingClientRect();
      pointer.x = e.clientX - rect.left;
      pointer.y = e.clientY - rect.top;
      cancelAnimationFrame(raf);
      raf = requestAnimationFrame(draw);
    };
    const onLeave = () => {
      pointer.x = -9999;
      pointer.y = -9999;
      draw();
    };

    const ro = new ResizeObserver(resize);
    ro.observe(canvas);
    resize();
    window.addEventListener('pointermove', onMove, { passive: true });
    window.addEventListener('pointerleave', onLeave);
    return () => {
      cancelAnimationFrame(raf);
      ro.disconnect();
      window.removeEventListener('pointermove', onMove);
      window.removeEventListener('pointerleave', onLeave);
    };
  }, [gap, radius, proximity]);

  return <canvas ref={canvasRef} className={`rb-dotgrid${className ? ` ${className}` : ''}`} aria-hidden="true" />;
}
