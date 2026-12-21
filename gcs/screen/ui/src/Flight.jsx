import { useEffect, useRef, useState } from 'react';

import { SpotlightCard } from './components/ReactBits.jsx';
import { survivorLook, survivorText } from './gcs.js';

const clock = (utc) => new Date(utc * 1000).toLocaleTimeString([], { hour12: false });
const spaced = (word) => word.replace(/([a-z])([A-Z])/g, (_, a, b) => `${a} ${b.toLowerCase()}`);

function doing(r, snap, scout) {
  if (r.launch.countdown_until) return `Launching in ${Math.max(0, Math.ceil(r.launch.countdown_until - snap.now))} s`;
  if (r.launch.state === 'NotLaunched') return `Not launched: ${r.launch.reason}`;
  if (!r.state) return 'Waiting for telemetry';
  if (scout && r.strip) return `${spaced(r.state)} · strip ${r.strip}`;
  if (!scout && r.target) {
    const node = snap.survivors[r.target]?.node;
    return `${spaced(r.state)} · ${node ? `Node ${node}` : r.target}`;
  }
  return spaced(r.state);
}

/** Newest frame, fetched again once it arrived. An endless MJPEG stream per drone held one of the browser's
 * 6 connections to the GCS each, and the state requests and buttons then waited behind them. */
function LiveVideo({ d, alt }) {
  const [n, setN] = useState(0);
  const next = () => setTimeout(() => setN((x) => x + 1), 200);
  return <img src={`/api/video/${d}?n=${n}`} alt={alt} onLoad={next} onError={next} />;
}

/** One drone's live video, large, above the screen. Closes with Close, Esc or a click beside it. */
function BigVideo({ d, name, live, onClose }) {
  const dialog = useRef(null);
  useEffect(() => dialog.current.showModal(), []);
  return (
    <dialog ref={dialog} className={`video-dialog drone-${d}`} onClose={onClose}
      onClick={(e) => e.target === dialog.current && dialog.current.close()}>
      <div className="video-dialog-head">
        <span className="drone-title"><i className="dot" />{name}</span>
        <button type="button" className="button sm" onClick={() => dialog.current.close()}>Close</button>
      </div>
      <div className="video-dialog-picture">
        {live ? <LiveVideo d={d} alt={`Live video from the ${name}`} /> : <span>No video</span>}
      </div>
    </dialog>
  );
}

function DroneCard({ d, snap, lost, act }) {
  const [big, setBig] = useState(false);
  const r = snap.drones[d];
  const cfg = snap.setup.drones[d];
  const up = snap.up[d];
  const low = r.battery != null && r.battery <= snap.setup.settings.battery_low_pct;
  const pct = r.battery == null ? 0 : Math.max(0, Math.min(100, r.battery));
  return (
    <SpotlightCard as="section" className={`drone-card drone-${d}`}>
      <div className="drone-head">
        <span className="drone-title"><i className="dot" />{cfg.name}</span>
        <span className="doing">{doing(r, snap, cfg.role === 'scout')}</span>
      </div>
      <div className="drone-body">
        <button type="button" className="video" onClick={() => setBig(true)} title="Enlarge the video"
          aria-label={`Enlarge the video of the ${cfg.name}`}>
          {up.video ? <LiveVideo d={d} alt="" /> : <span>No video</span>}
        </button>
        {big && <BigVideo d={d} name={cfg.name} live={up.video} onClose={() => setBig(false)} />}
        <div className="facts">
          <div className="bat-row">
            <div className={`battery${low ? ' low' : ''}`}><i style={{ width: `${pct}%` }} /></div>
            <span className={`bat-val${low ? ' bad' : ''}`}>{r.battery == null ? '—' : `${Math.round(r.battery)}%`}</span>
          </div>
          <dl>
            <div><dt>Alt</dt><dd>{r.height == null ? '—' : `${r.height.toFixed(0)} m`}</dd></div>
            <div><dt>Mode</dt><dd>{r.mode ?? '—'}</dd></div>
            {cfg.role !== 'scout' && <div><dt>At base</dt><dd>{snap.kits_at_base}</dd></div>}
            {cfg.role !== 'scout' && <div><dt>Kits aboard</dt><dd>{snap.x8.kits ?? r.kits ?? '—'}</dd></div>}
          </dl>
          <div className="links">
            <span className={`link-pill ${up.lora ? 'good' : 'bad'}`}><i className="dot" />{up.lora ? 'LoRa ok' : 'LoRa down'}</span>
            <span className={`link-pill ${up.wifi ? 'good' : 'bad'}`}><i className="dot" />{up.wifi ? 'Wi-Fi ok' : 'Wi-Fi down'}</span>
          </div>
          {r.lost && <p className="tag danger">Both links lost</p>}
          {r.pilot && <p className="tag warn">Safety pilot control</p>}
          {r.error && <p className="tag danger">{r.error}</p>}
          {snap.safe_to_approach.includes(d) && <p className="tag ok">Safe to approach</p>}
          {snap.can_launch.includes(d) && (
            <button type="button" className="button primary sm" disabled={lost} onClick={() => act('late_launch', { drone: d })}>
              Launch {cfg.name}
            </button>
          )}
          {snap.can_retry?.includes(d) && (
            <button type="button" className="button sm" disabled={lost} onClick={() => act('retry', { drone: d })}>
              Retry {cfg.name}
            </button>
          )}
        </div>
      </div>
    </SpotlightCard>
  );
}

export function Drones(props) {
  return <aside className="panel drones">{Object.keys(props.snap.drones).map((d) => <DroneCard key={d} d={d} {...props} />)}</aside>;
}

function pictureOf(s, images) {
  return s.proofs[0] ?? Object.keys(s.sightings).flatMap((id) => images[id]?.paths ?? [])[0];
}

export function Found({ snap }) {
  const survivors = Object.values(snap.survivors).sort((a, b) => b.node - a.node);
  return (
    <section className="panel found" aria-label="Survivors">
      <header className="pane-head"><h2>Survivors</h2><span>{survivors.length}</span></header>
      <div className="found-list">
        {survivors.length === 0 && <p className="empty">No confirmed nodes yet.</p>}
        {survivors.map((s) => {
          const picture = pictureOf(s, snap.images);
          const look = survivorLook(s);
          return (
            <SpotlightCard as="article" key={s.id} className={`surv-card ${look}`}>
              {picture ? <img src={`/api/pictures/${picture}`} alt={`Node ${s.node}`} /> : <div className="no-picture">No photo</div>}
              <div className="surv-meta">
                <h3><i className={`dot ${look}`} />Node {s.node}</h3>
                <p>{survivorText(s, snap.started_at)}</p>
              </div>
            </SpotlightCard>
          );
        })}
      </div>
    </section>
  );
}

function formatMessage(text, survivors) {
  return text.replace(/Survivor (\d+-\d+)/g, (match, id) => {
    const node = survivors[id]?.node;
    return node ? `Node ${node}` : match;
  });
}

export function Messages({ snap }) {
  const items = snap.messages.map((m, i) => ({ ...m, id: `${m.time}-${i}` })).reverse();
  return (
    <section className="panel messages" aria-label="Messages">
      <header className="pane-head"><h2>Event log</h2><span>{items.length}</span></header>
      <div className="msg-list">
        {items.length === 0 && <p className="empty">Mission events appear here.</p>}
        {items.map((m) => (
          <div key={m.id} className="message">
            <time>{clock(m.time)}</time>
            <span>{formatMessage(m.text, snap.survivors)}</span>
          </div>
        ))}
      </div>
    </section>
  );
}
