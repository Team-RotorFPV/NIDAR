import { useEffect, useRef, useState } from 'react';

import { SpotlightCard } from './components/ReactBits.jsx';

/** Desktop-only engine status & log drawer (shown only when running inside Electron). */
export default function EngineDrawer({ onClose, restartLocked }) {
  const [restartError, setRestartError] = useState('');
  const restart = async () => {
    const result = await window.desktop.reconfigure();
    if (!result.ok) setRestartError(result.error);
  };
  const [info, setInfo] = useState(null);
  const [logs, setLogs] = useState([]);
  const logRef = useRef(null);

  useEffect(() => {
    let active = true;
    const load = async () => {
      const [status, recent] = await Promise.all([
        window.desktop.getStatus(),
        window.desktop.getLogs(),
      ]);
      if (!active) return;
      setInfo(status);
      setLogs(recent);
    };
    load();
    const off = window.desktop.onLog((entry) => {
      setLogs((prev) => [...prev.slice(-199), entry]);
    });
    const timer = setInterval(load, 2500);
    return () => {
      active = false;
      off?.();
      clearInterval(timer);
    };
  }, []);

  useEffect(() => {
    if (logRef.current) logRef.current.scrollTop = logRef.current.scrollHeight;
  }, [logs.length]);

  const modelLabel = info?.config?.modelMode === 'bundled'
    ? 'qwen3.5:4b (bundled offline)'
    : info?.config?.modelMode === 'external'
      ? `${info.config.externalModel || 'qwen3.6:35b-a3b'} (external Ollama)`
      : info?.config?.modelMode === 'yolo'
        ? info.config.yoloPath?.split(/[\\/]/).pop() || 'YOLO .pt'
        : 'Disabled';

  return (
    <div className="drawer-backdrop" role="dialog" aria-modal="true" aria-label="Engine settings"
      onClick={(e) => e.target === e.currentTarget && onClose()}>
      <SpotlightCard className="engine-drawer">
        <header className="drawer-head">
          <div>
            <h2>Engine &amp; runtime</h2>
            <p className="muted">Local backend, Ollama vision runner, and radio transport.</p>
          </div>
          <button type="button" className="button sm" onClick={onClose}>Close</button>
        </header>

        {info && (
          <dl className="engine-grid">
            <div><dt>Backend</dt><dd className={info.backendRunning ? 'good' : 'bad'}>{info.backendRunning ? 'Running' : 'Stopped'}</dd></div>
            <div><dt>Picture model</dt><dd>{modelLabel}</dd></div>
            <div><dt>Ollama</dt><dd className={info.ollamaRunning ? 'good' : 'muted'}>{info.ollamaRunning ? `Managed (${info.ollamaUrl})` : info.ollamaUrl || 'External / off'}</dd></div>
            <div><dt>Network</dt><dd>{info.config?.lan ? `LAN :${info.config.port}` : `Loopback :${info.config?.port ?? 8000}`}</dd></div>
            <div><dt>LoRa port</dt><dd>{info.config?.loraPort || 'Wi-Fi only'}</dd></div>
            <div><dt>Config folder</dt><dd className="mono">{info.configDir || 'Bundled default'}</dd></div>
            <div><dt>Mission folder</dt><dd className="mono">{info.runFolder || '—'}</dd></div>
          </dl>
        )}

        <div className="drawer-actions">
          <button type="button" className="button sm" onClick={() => window.desktop.openLogsFolder()}>Open logs folder</button>
          <button type="button" className="button sm primary" disabled={restartLocked} onClick={restart}>
            Change settings / restart engine
          </button>
        </div>

        {restartLocked && <p className="muted">Restart unavailable during a mission, while armed or when disconnected.</p>}
        {restartError && <p role="alert">{restartError}</p>}
        <div className="drawer-logs" ref={logRef} aria-label="Engine logs">
          {logs.length === 0 && <p className="muted">No engine output yet.</p>}
          {logs.map((entry, idx) => (
            <div key={`${entry.ts}-${idx}`} className={`log-line ${entry.source}`}>
              <span className="log-src">{entry.source}</span>
              <span>{entry.line}</span>
            </div>
          ))}
        </div>
      </SpotlightCard>
    </div>
  );
}
