import { useEffect, useState } from 'react';

import { minutes, survivorLook } from './gcs.js';

export default function Report({ snap }) {
  const [report, setReport] = useState(null);
  const reportKey = JSON.stringify([snap.stage, snap.ended_at, snap.images, snap.survivors]);
  useEffect(() => {
    fetch('/api/report').then((r) => r.json()).then(setReport);
  }, [reportKey]);

  if (!report) return <main className="report"><p className="empty">The report becomes available once the mission starts.</p></main>;
  const searched = Object.values(report.strips);
  const doneStrips = searched.filter((s) => s === 'Done').length;
  return (
    <main className="report">
      <div className="report-inner">
        <header className="report-head">
          <div>
            <h1>{report.kits_delivered} of {report.survivors.length} survivors got a kit{report.mission_s != null && <> in {minutes(report.mission_s)}</>}</h1>
            <p className="muted">
              {doneStrips} of {searched.length} strips searched
              {report.finish_reason && ` · ended by ${report.finish_reason}`}
            </p>
          </div>
          <a className="button" href="/api/report/export" download="report.json">Save report</a>
        </header>

        <div className="summary-grid">
          <div><span>Duration</span><strong>{report.mission_s == null ? '—' : minutes(report.mission_s)}</strong></div>
          <div><span>Strips searched</span><strong>{doneStrips} / {searched.length}</strong></div>
          <div><span>Survivors found</span><strong>{report.survivors.length}</strong></div>
          <div><span>Kits delivered</span><strong>{report.kits_delivered}</strong></div>
        </div>

        {snap.stage === 'Done' && report.never_seen_disarmed.length > 0 && (
          <p className="notice danger" role="alert">
            Do not walk up to {report.never_seen_disarmed.map((d) => snap.setup.drones[d].name).join(' and ')}.{' '}
            {report.never_seen_disarmed.length === 1 ? 'It never said that it is disarmed.' : 'They never said that they are disarmed.'}
          </p>
        )}

        <div className="table-wrap">
          <table>
            <thead>
              <tr><th>Survivor</th><th>Status</th><th>Position</th><th>Found</th><th>Kit delivered</th><th>Photos</th></tr>
            </thead>
            <tbody>
              {report.survivors.length === 0 && (
                <tr><td colSpan={6} className="muted">No survivors recorded.</td></tr>
              )}
              {report.survivors.map((s) => {
                const look = survivorLook(s);
                return (
                  <tr key={s.id}>
                    <td><strong>{s.id}</strong></td>
                    <td><span className={`status-pill ${look}`}><i className="dot" />{s.kit ? 'Delivered' : s.status}</span></td>
                    <td className="mono">{s.lat.toFixed(7)}, {s.lon.toFixed(7)}</td>
                    <td className="mono">{minutes(s.found_s)}</td>
                    <td className="mono">{s.delivered_s == null ? '—' : minutes(s.delivered_s)}</td>
                    <td>
                      <div className="thumbs">
                        {[...s.pictures, ...s.proofs].map((p) => (
                          <a key={p} href={`/api/pictures/${p}`} target="_blank" rel="noreferrer">
                            <img src={`/api/pictures/${p}`} alt={`Survivor ${s.id}`} />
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
