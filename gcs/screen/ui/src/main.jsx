import { StrictMode, useEffect, useState } from 'react';
import { createRoot } from 'react-dom/client';

import { CountUp, DecryptedText, DotGrid, ShinyText } from './components/ReactBits.jsx';
import EngineDrawer from './EngineDrawer.jsx';
import { Drones, Found, Messages } from './Flight.jsx';
import { BEFORE_START, minutes, useAlarm, useGcs } from './gcs.js';
import HoldConfirm from './HoldConfirm.jsx';
import Map from './Map.jsx';
import Report from './Report.jsx';
import Setup from './Setup.jsx';
import './style.css';

const PAGES = ['Setup', 'Flight', 'Report'];
const HAS_DESKTOP = typeof window !== 'undefined' && Boolean(window.desktop);

function Clock({ snap }) {
  const end = snap.ended_at ?? snap.now;
  const seconds = snap.started_at == null ? 0 : Math.max(0, Math.floor(end - snap.started_at));
  const left = snap.setup.settings.all_back_by_s - seconds;
  return (
    <div className="clock" role="timer" aria-label={`Mission time ${minutes(seconds)}`}>
      <strong>{minutes(seconds)}</strong>
      {snap.started_at != null && snap.ended_at == null && (
        <small className={left < 120 ? 'warn' : ''}>{left > 0 ? `${minutes(left)} left` : 'Return time'}</small>
      )}
    </div>
  );
}

function padText({ pad, setup }) {
  const name = (d) => setup.drones[d].name;
  const blocked = Object.keys(pad.blocked);
  if (blocked.length) return `Blocked (${blocked.map(name).join(', ')})`;
  return pad.user ? `${pad.user.why} (${name(pad.user.drone)})` : 'Free';
}

function Reload({ snap, act }) {
  const [added, setAdded] = useState('');
  const aboard = snap.drones['3'].kits;
  const left = snap.kits_at_base;
  const count = Number(added);
  const valid = added !== '' && Number.isInteger(count) && count >= (aboard ? 0 : 1) && count <= left;
  return (
    <div className="notice ok load">
      <strong>Safe to load</strong>
      <span>{aboard} aboard / {left} at base</span>
      <label>Kits added <input type="number" min={aboard ? 0 : 1} max={left} step="1"
        value={added} onChange={e => setAdded(e.target.value)} /></label>
      {valid && <span>{aboard + count} aboard / {left - count} left at base. Clear the pad.</span>}
      <button type="button" className="button primary sm" disabled={!valid || aboard !== snap.x8.kits}
        onClick={() => act('kits_loaded', { added: count })}>Loaded, launch</button>
    </div>
  );
}

function App() {
  const { snap, lost, error, clearError, act } = useGcs();
  const [page, setPage] = useState(null);
  const [engineOpen, setEngineOpen] = useState(false);
  const stage = snap?.stage;
  const alarm = snap?.pad.alarm_since != null;
  useAlarm(alarm);
  useEffect(() => {
    if (stage) setPage(BEFORE_START.includes(stage) ? 'Setup' : stage === 'Done' ? 'Report' : 'Flight');
  }, [stage === 'Done', stage && BEFORE_START.includes(stage)]);

  if (!snap || !page) {
    return (
      <div className="waiting">
        <DotGrid />
        <div className="waiting-card">
          <span className="conn-dot pulse" aria-hidden="true" />
          <p>{lost ? 'Cannot reach the GCS server. Check that it is running.' : <DecryptedText text="Establishing GCS telemetry link..." />}</p>
        </div>
      </div>
    );
  }

  const strips = Object.values(snap.strips);
  const survivors = Object.values(snap.survivors);
  const flying = !BEFORE_START.includes(stage) && stage !== 'Done';
  const doneStrips = strips.filter((s) => s.status === 'Done').length;
  const totalStrips = strips.length || snap.plan?.strips.length || 0;
  const delivered = survivors.filter((s) => s.kit).length;
  const stageTone = stage === 'Emergency' ? 'bad' : stage === 'Ready' || stage === 'Running' ? 'good' : '';

  return (
    <div className={`app page-${page}`}>
      <header className="bar">
        <div className="bar-brand">
          <span className={`conn-dot ${lost ? 'bad' : 'good pulse'}`} aria-hidden="true" />
          <span className="brand-name"><ShinyText>RescueSwarm</ShinyText></span>
        </div>
        <span className="sep" aria-hidden="true" />
        <Clock snap={snap} />
        <span className="sep" aria-hidden="true" />
        <dl>
          <div><dt>Stage</dt><dd className={stageTone}>{stage}</dd></div>
          <div><dt>Strips</dt><dd><CountUp value={doneStrips} />/{totalStrips}</dd></div>
          <div><dt>Survivors</dt><dd><CountUp value={survivors.length} /></dd></div>
          <div><dt>Delivered</dt><dd><CountUp value={delivered} /></dd></div>
          <div><dt>Pad</dt><dd>{padText(snap)}</dd></div>
        </dl>
        <nav aria-label="Views">
          {PAGES.map((p) => (
            <button key={p} type="button" aria-current={p === page ? 'page' : undefined} onClick={() => setPage(p)}>{p}</button>
          ))}
        </nav>
        {HAS_DESKTOP && (
          <button type="button" className="button sm engine-btn" onClick={() => setEngineOpen(true)}>
            Engine
          </button>
        )}
        {flying && (
          <div className="emergency">
            <span className="sep" aria-hidden="true" />
            <button type="button" className="button sm" onClick={() => act('return_all')}>Return all</button>
            <HoldConfirm holdTime={2000} doneLabel="Landing all" onHold={() => act('land_all')}>
              Hold to land all
            </HoldConfirm>
          </div>
        )}
      </header>

      {(alarm || lost || (snap.safe_to_load && !lost) || error) && (
        <div className="alerts" aria-live="assertive">
          {alarm && (
            <p className="notice danger alarm">
              <strong>Leave the pad.</strong>
              <span>A drone needs to land now.</span>
            </p>
          )}
          {lost && (
            <p className="notice danger">
              <span>The GCS does not answer. Displayed telemetry is stale.</span>
            </p>
          )}
          {snap.safe_to_load && !lost && !alarm && <Reload key={snap.pad.user?.since} snap={snap} act={act} />}
          {error && (
            <p className="notice danger">
              <span>{error}</span>
              <button type="button" className="button sm" onClick={clearError}>Dismiss</button>
            </p>
          )}
        </div>
      )}

      {page === 'Report' ? <Report snap={snap} lost={lost} act={act} /> : (
        <div className={`workspace workspace-${page}`}>
          {page === 'Setup' && <Setup snap={snap} lost={lost} act={act} />}
          <Map snap={snap} />
          {page === 'Flight' && <><Drones snap={snap} lost={lost} act={act} /><Found snap={snap} /><Messages snap={snap} /></>}
        </div>
      )}

      {engineOpen && <EngineDrawer restartLocked={flying || lost || Object.values(snap.drones).some(d => d.armed)} onClose={() => setEngineOpen(false)} />}
    </div>
  );
}

createRoot(document.getElementById('root')).render(<StrictMode><App /></StrictMode>);
