import { useEffect, useState } from 'react';

import { CountUp, DotGrid, SpotlightCard } from './components/ReactBits.jsx';
import { lastFailure, minutes } from './gcs.js';

export default function Report({ snap, lost = false, act }) {
  const [raw, setReport] = useState(null);
  const reportKey = JSON.stringify([snap.stage, snap.ended_at, snap.images, snap.survivors]);
  useEffect(() => {
    fetch('/api/report').then((r) => r.json()).then(setReport);
  }, [reportKey]);

  if (!raw) return <main className="report"><p className="empty">The report becomes available once the mission starts.</p></main>;
  const survivors = raw.survivors
    .filter((s) => snap.survivors[s.id] && (s.status === 'Confirmed' || s.kit))
    .map((s) => ({ ...s, node: snap.survivors[s.id].node }))
    .sort((a, b) => a.node - b.node);
  const report = { ...raw, survivors };
  const searched = Object.values(report.strips);
  const doneStrips = searched.filter((s) => s === 'Done').length;
  return (
    <main className="report">
      <DotGrid />
      <div className="report-inner">
        <header className="report-head">
          <div>
            <h1>{report.kits_delivered} of {report.survivors.length} survivors got a kit{report.mission_s != null && <> in {minutes(report.mission_s)}</>}</h1>
            <p className="muted">
              {doneStrips} of {searched.length} strips searched
              {report.kits_start != null && <> / Started with {report.kits_start} kits / {report.kits_aboard ?? '?'} aboard / {report.kits_at_base} at base</>}
              {report.finish_reason && ` · ended by ${report.finish_reason}`}
            </p>
          </div>
          <a className="button" href={'data:application/json;charset=utf-8,' + encodeURIComponent(JSON.stringify(report, null, 2))} download="report.json">Save report</a>
        </header>

        <div className="summary-grid">
          <SpotlightCard><span>Duration</span><strong>{report.mission_s == null ? '—' : minutes(report.mission_s)}</strong></SpotlightCard>
          <SpotlightCard><span>Strips searched</span><strong><CountUp value={doneStrips} /> / {searched.length}</strong></SpotlightCard>
          <SpotlightCard><span>Confirmed nodes</span><strong><CountUp value={report.survivors.length} /></strong></SpotlightCard>
          <SpotlightCard><span>Kits delivered</span><strong><CountUp value={report.kits_delivered} /></strong></SpotlightCard>
        </div>

        {snap.stage === 'Done' && report.kits_delivered === 0 && (
          <p className="notice danger" role="status">Mission ended without a kit delivery.</p>
        )}

        {snap.stage === 'Done' && report.never_seen_disarmed.length > 0 && (
          <p className="notice danger" role="alert">
            Do not walk up to {report.never_seen_disarmed.map((d) => snap.setup.drones[d].name).join(' and ')}.{' '}
            {report.never_seen_disarmed.length === 1 ? 'It never said that it is disarmed.' : 'They never said that they are disarmed.'}
          </p>
        )}

        {snap.stage === 'Done' && act && (snap.can_retry_all || snap.can_retry?.length > 0) && (
          <SpotlightCard className="retry-panel">
            <div>
              <strong>Time left: {minutes(Math.max(0, snap.setup.settings.all_back_by_s - Math.max(0, snap.now - snap.started_at)))}</strong>
              <p className="muted">Reopen finished strips or undelivered confirmed nodes without clearing delivered kits.</p>
            </div>
            <div className="drawer-actions">
              {snap.can_retry_all && (
                <button type="button" className="button primary sm" disabled={lost} onClick={() => act('retry')}>
                  Continue mission
                </button>
              )}
              {(snap.can_retry ?? []).map((d) => (
                <button key={d} type="button" className="button sm" disabled={lost} onClick={() => act('retry', { drone: d })}>
                  Retry {snap.setup.drones[d].name}
                </button>
              ))}
            </div>
          </SpotlightCard>
        )}

        <div className="table-wrap">
          <table>
            <thead>
              <tr><th>Node</th><th>X8</th><th>Position</th><th>Found</th><th>Kit delivered</th><th>Photos</th></tr>
            </thead>
            <tbody>
              {report.survivors.length === 0 && (
                <tr><td colSpan={6} className="muted">No confirmed nodes.</td></tr>
              )}
              {report.survivors.map((s) => {
                return (
                  <tr key={s.id}>
                    <td><strong>Node {s.node}</strong></td>
                    <td>{s.kit ? 'Delivered' : ({ Active: 'Going there', Queued: 'Queued', Open: 'Waiting', NotFound: 'Not found', ReleaseFault: 'Inspect kit release', Unknown: 'Checking' }[s.job] ?? s.job)}
                      {!s.kit && lastFailure(s) && <div className="muted">Previous attempt &middot; {lastFailure(s)}</div>}
                    </td>
                    <td className="mono">{s.lat.toFixed(7)}, {s.lon.toFixed(7)}</td>
                    <td className="mono">{minutes(s.found_s)}</td>
                    <td className="mono">{s.delivered_s == null ? '—' : minutes(s.delivered_s)}</td>
                    <td>
                      <div className="thumbs">
                        {[...s.pictures, ...s.proofs].map((p) => (
                          <a key={p} href={`/api/pictures/${p}`} target="_blank" rel="noreferrer">
                            <img src={`/api/pictures/${p}`} alt={`Node ${s.node}`} />
                          </a>
                        ))}
                      </div>
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      </div>
    </main>
  );
}
