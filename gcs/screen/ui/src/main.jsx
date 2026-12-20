import { StrictMode, useEffect, useState } from 'react';
import { createRoot } from 'react-dom/client';

import { Drones, Found, Messages } from './Flight.jsx';
import { BEFORE_START, minutes, useAlarm, useGcs } from './gcs.js';
import HoldConfirm from './HoldConfirm.jsx';
import Map from './Map.jsx';
import Report from './Report.jsx';
import Setup from './Setup.jsx';
import './style.css';

const PAGES = ['Setup', 'Flight', 'Report'];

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

function App() {
  const { snap, lost, error, clearError, act } = useGcs();
  const [page, setPage] = useState(null);
  const stage = snap?.stage;
  const alarm = snap?.pad.alarm_since != null;
  useAlarm(alarm);
  useEffect(() => {
    if (stage) setPage(BEFORE_START.includes(stage) ? 'Setup' : stage === 'Done' ? 'Report' : 'Flight');
  }, [stage === 'Done', stage && BEFORE_START.includes(stage)]);

  if (!snap || !page) {
    return <p className="waiting">{lost ? 'Cannot reach the GCS server. Check that it is running.' : 'Connecting to GCS...'}</p>;
  }

  const strips = Object.values(snap.strips);
  const survivors = Object.values(snap.survivors);
  const flying = !BEFORE_START.includes(stage) && stage !== 'Done';
  const doneStrips = strips.filter((s) => s.status === 'Done').length;
  const totalStrips = strips.length || snap.plan?.strips.length || 0;

  return (
    <div className={`app page-${page}`}>
      <header className="bar">
        <div className="bar-brand">
          <span className={`conn-dot ${lost ? 'bad' : 'good'}`} aria-hidden="true" />
          <span className="brand-name">RescueSwarm</span>
        </div>
        <span className="sep" aria-hidden="true" />
        <Clock snap={snap} />
        <span className="sep" aria-hidden="true" />
        <dl>
          <div><dt>Stage</dt><dd>{stage}</dd></div>
          <div><dt>Strips</dt><dd>{doneStrips}/{totalStrips}</dd></div>
          <div><dt>Survivors</dt><dd>{survivors.length}</dd></div>
          <div><dt>Delivered</dt><dd>{survivors.filter((s) => s.kit).length}</dd></div>
          <div><dt>Pad</dt><dd>{padText(snap)}</dd></div>
        </dl>
        <nav aria-label="Views">
          {PAGES.map((p) => (
            <button key={p} type="button" aria-current={p === page ? 'page' : undefined} onClick={() => setPage(p)}>{p}</button>
          ))}
        </nav>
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
          {snap.safe_to_load && !lost && (
            <p className="notice ok load">
              <strong>Safe to load.</strong>
              <span>Swap kits on the X8, then clear the pad.</span>
              <button type="button" className="button primary sm" onClick={() => act('kits_loaded')}>Loaded, launch</button>
            </p>
          )}
          {error && (
            <p className="notice danger">
              <span>{error}</span>
              <button type="button" className="button sm" onClick={clearError}>Dismiss</button>
            </p>
          )}
        </div>
      )}

      {page === 'Report' ? <Report snap={snap} /> : (
        <div className={`workspace workspace-${page}`}>
          {page === 'Setup' && <Setup snap={snap} lost={lost} act={act} />}
          <Map snap={snap} />
          {page === 'Flight' && <><Drones snap={snap} lost={lost} act={act} /><Found snap={snap} /><Messages snap={snap} /></>}
        </div>
      )}
    </div>
  );
}

createRoot(document.getElementById('root')).render(<StrictMode><App /></StrictMode>);
