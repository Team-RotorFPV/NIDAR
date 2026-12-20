import { survivorLook, survivorText } from './gcs.js';

const clock = (utc) => new Date(utc * 1000).toLocaleTimeString([], { hour12: false });
const spaced = (word) => word.replace(/([a-z])([A-Z])/g, (_, a, b) => `${a} ${b.toLowerCase()}`);

function doing(r, snap, scout) {
  if (r.launch.countdown_until) return `Launching in ${Math.max(0, Math.ceil(r.launch.countdown_until - snap.now))} s`;
  if (r.launch.state === 'NotLaunched') return `Not launched: ${r.launch.reason}`;
  if (!r.state) return 'Waiting for telemetry';
  if (scout && r.strip) return `${spaced(r.state)} · strip ${r.strip}`;
  if (!scout && r.target) return `${spaced(r.state)} · ${r.target}`;
  return spaced(r.state);
}

function DroneCard({ d, snap, lost, act }) {
  const r = snap.drones[d];
  const cfg = snap.setup.drones[d];
  const up = snap.up[d];
  const low = r.battery != null && r.battery <= snap.setup.settings.battery_low_pct;
  const pct = r.battery == null ? 0 : Math.max(0, Math.min(100, r.battery));
  return (
    <section className={`drone-card drone-${d}`}>
      <div className="drone-head">
        <span className="drone-title"><i className="dot" />{cfg.name}</span>
        <span className="doing">{doing(r, snap, cfg.role === 'scout')}</span>
      </div>
      <div className="drone-body">
        <div className="video">
          {up.video ? <img src={`/api/video/${d}`} alt={`Live video from the ${cfg.name}`} /> : <span>No video</span>}
        </div>
        <div className="facts">
          <div className="bat-row">
            <div className={`battery${low ? ' low' : ''}`}><i style={{ width: `${pct}%` }} /></div>
            <span className={`bat-val${low ? ' bad' : ''}`}>{r.battery == null ? '—' : `${Math.round(r.battery)}%`}</span>
          </div>
          <dl>
            <div><dt>Alt</dt><dd>{r.height == null ? '—' : `${r.height.toFixed(0)} m`}</dd></div>
            <div><dt>Mode</dt><dd>{r.mode ?? '—'}</dd></div>
            {cfg.role !== 'scout' && <div><dt>Kits</dt><dd>{snap.x8.kits ?? r.kits ?? '—'}</dd></div>}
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
        </div>
      </div>
    </section>
  );
}

export function Drones(props) {
  return <aside className="panel drones">{Object.keys(props.snap.drones).map((d) => <DroneCard key={d} d={d} {...props} />)}</aside>;
}

function pictureOf(s, images) {
  return s.proofs[0] ?? Object.keys(s.sightings).flatMap((id) => images[id]?.paths ?? [])[0];
}

export function Found({ snap }) {
  const survivors = Object.values(snap.survivors).reverse();
  return (
    <section className="panel found" aria-label="Survivors">
      <header className="pane-head"><h2>Survivors</h2><span>{survivors.length}</span></header>
      <div className="found-list">
        {survivors.length === 0 && <p className="empty">No survivors reported yet.</p>}
        {survivors.map((s) => {
          const picture = pictureOf(s, snap.images);
          const look = survivorLook(s);
          return (
            <article key={s.id} className={`surv-card ${look}`}>
              {picture ? <img src={`/api/pictures/${picture}`} alt={`Survivor ${s.id}`} /> : <div className="no-picture">No photo</div>}
              <div className="surv-meta">
                <h3><i className={`dot ${look}`} />{s.id}</h3>
                <p>{survivorText(s, snap.started_at)}</p>
              </div>
            </article>
          );
        })}
      </div>
    </section>
  );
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
            <span>{m.text}</span>
          </div>
        ))}
      </div>
    </section>
  );
}
