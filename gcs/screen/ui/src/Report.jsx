import { useEffect, useState } from 'react';

import { isConfirmed, lastFailure, minutes, survivorCounts, survivorLabel } from './gcs.js';

export default function Report({ snap, lost = false, act }) {
  const [raw, setReport] = useState(null);
  const reportKey = JSON.stringify([snap.stage, snap.ended_at, snap.images, snap.survivors]);
  useEffect(() => {
    fetch('/api/report').then((r) => r.json()).then(setReport);
  }, [reportKey]);

  if (!raw) return <main className="report"><p className="empty">The report becomes available once the mission starts.</p></main>;
  const allSurvivors = raw.survivors
    .filter((s) => snap.survivors[s.id])
    .map((s) => (isConfirmed(s) ? { ...s, node: snap.survivors[s.id].node } : { ...s, node: null, number: snap.survivors[s.id].number, rejected: snap.survivors[s.id].rejected }))
    .sort((a, b) => {
      const ac = isConfirmed(a);
      const bc = isConfirmed(b);
      if (ac !== bc) return ac ? -1 : 1;
      if (ac) return a.node - b.node;
      return (a.found_s ?? 0) - (b.found_s ?? 0) || a.id.localeCompare(b.id);
    });
  const confirmed = allSurvivors.filter(isConfirmed);
  const others = allSurvivors.filter((s) => !isConfirmed(s));
  const report = { ...raw, survivors: confirmed };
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
              {report.kits_start != null && <> · Started with {report.kits_start} kits, {report.kits_aboard ?? '?'} aboard and {report.kits_at_base} at base</>}
              {others.length > 0 && ` · ${survivorCounts(others)}`}
              {report.finish_reason && ` · ended by ${report.finish_reason}`}
            </p>
          </div>
          <a className="button" href={'data:application/json;charset=utf-8,' + encodeURIComponent(JSON.stringify(report, null, 2))} download="report.json">Save report</a>
        </header>

        {snap.stage === 'Done' && report.kits_delivered === 0 && (
          <p className="notice danger" role="status">Mission ended without a kit delivery.</p>
        )}

        {snap.stage === 'Done' && report.never_seen_disarmed.length > 0 && (
          <p className="notice danger" role="alert">
            Do not walk up to {report.never_seen_disarmed.map((d) => snap.setup.drones[d].name).join(' and ')}.{' '}
            {report.never_seen_disarmed.length === 1 ? 'It never said that it is disarmed.' : 'They never said that they are disarmed.'}
          </p>
        )}

        {snap.stage === 'Done' && (
          <div className="retry-panel">
            <div>
              <strong>Time left: {minutes(Math.max(0, snap.setup.settings.all_back_by_s - Math.max(0, snap.now - snap.started_at)))}</strong>
              <p className="muted">
                {snap.blocked?.continue?.length
                  ? `Continue is not possible: ${snap.blocked.continue.join('; ')}.`
                  : 'Continue flies the strips and people that are left.'}
              </p>
              <p className="muted">Restart mission starts from zero with the same plan. This report is kept. Restart one drone on its card in Flight.</p>
            </div>
          </div>
        )}

        <div className="table-wrap">
          <table>
            <thead>
              <tr><th>Node</th><th>X8</th><th>Position</th><th>Found</th><th>Kit delivered</th><th>Photos</th></tr>
            </thead>
            <tbody>
              {allSurvivors.length === 0 && (
                <tr><td colSpan={6} className="muted">No survivors recorded.</td></tr>
              )}
              {allSurvivors.map((s) => {
                const label = survivorLabel(s);
                const confirmedRow = isConfirmed(s);
                return (
                  <tr key={s.id}>
                    <td>
                      <strong>{label}</strong>
                      {!confirmedRow && <div className="muted">{s.rejected ? 'The laptop sees no person' : s.status === 'Doubtful' ? 'The laptop could not check it' : 'Picture check pending'}</div>}
                    </td>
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
                            <img src={`/api/pictures/${p}`} alt={label} />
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
