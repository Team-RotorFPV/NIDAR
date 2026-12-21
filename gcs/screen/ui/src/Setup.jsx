import { useEffect, useState } from 'react';

import { SpotlightCard, StarBorder } from './components/ReactBits.jsx';
import { BEFORE_START, hectares, minutes, seenWidth } from './gcs.js';

const STEP_OF = { Setup: 1, Planned: 3, Uploaded: 4, Ready: 4 };
const STEPS = [
  { id: 1, short: 'Area', title: 'Load the area' },
  { id: 2, short: 'Plan', title: 'Make the plan' },
  { id: 3, short: 'Upload', title: 'Upload to the drones' },
  { id: 4, short: 'Ready', title: 'Start the mission' },
];

function Field({ label, unit, value, limits, disabled, onChange, step = "any" }) {
  return (
    <label className="field">
      <span className="field-label">{label}</span>
      <span className="field-box">
        <input type="number" step={step} value={value} min={limits?.[0]} max={limits?.[1]} disabled={disabled}
          onChange={(e) => onChange(e.target.value)} />
        <span className="field-unit">{unit}</span>
      </span>
    </label>
  );
}

function ReadyList({ snap }) {
  const { plan, setup } = snap;
  return (
    <div className="ready-list">
      {Object.entries(setup.drones).map(([d, cfg]) => {
        const v = snap.drones[d].verified;
        const uploaded = plan && v && v.checksum === plan.checksum && v.fence && v.setup && (cfg.role !== 'scout' || v.mission);
        const problems = snap.ready[d];
        return (
          <SpotlightCard key={d} className={`ready drone-${d}`}>
            <div className="ready-head">
              <span className="drone-title"><i className="dot" />{cfg.name}</span>
              <span className={`status-text ${problems.length ? 'bad' : 'good'}`}>{problems.length ? 'Not ready' : 'Ready'}</span>
            </div>
            {uploaded && <p className="ready-meta good">Plan uploaded and checked</p>}
            {problems.length > 0 && <ul>{problems.map((p) => <li key={p}>{p}</li>)}</ul>}
          </SpotlightCard>
        );
      })}
    </div>
  );
}

export default function Setup({ snap, lost, act }) {
  const { plan, setup, stage } = snap;
  const [step, setStep] = useState(STEP_OF[stage] ?? 4);
  const [edits, setEdits] = useState({});
  const { settings, drones, boundary, busy } = setup;
  const locked = !BEFORE_START.includes(stage);
  const off = locked || busy || lost;

  useEffect(() => setStep(STEP_OF[stage] ?? 4), [stage]);
  useEffect(() => { if (stage === 'Setup' && setup.boundary_gps) setStep(2); }, [stage, setup.boundary_gps?.length]);

  const value = (key, old) => edits[key] ?? old;
  const edit = (key) => (text) => setEdits({ ...edits, [key]: text });
  const scouts = Object.keys(drones).filter((d) => drones[d].role === 'scout');
  const width = scouts.length
    ? Math.min(...scouts.map((d) => seenWidth({ ...drones[d], height_m: Number(value(`${d}.height_m`, drones[d].height_m)) })))
    : 0;
  const overlap = edits.overlap ?? (width > 0 ? (100 * (1 - settings.strip_spacing_m / width)).toFixed(1) : '');

  const makePlan = async () => {
    const changed = { settings: {}, drones: {} };
    Object.entries(edits).forEach(([key, text]) => {
      const [d, name] = key.split('.');
      if (key === 'overlap') changed.settings.strip_spacing_m = Math.floor(width * (100 - text)) / 100;
      else if (name) (changed.drones[d] ??= {})[name] = Number(text);
      else changed.settings[key] = Number(text);
    });
    if (await act('plan', changed)) setEdits({});
  };
  const loadKml = async (e) => {
    const file = e.target.files[0];
    if (file) await act('load_kml', { kml: await file.text() });
    e.target.value = '';
  };
  const setting = (key, label, unit) => (
    <Field label={label} unit={unit} value={value(key, settings[key])} limits={settings.limits[key]} disabled={off} onChange={edit(key)} />
  );

  return (
    <aside className="panel setup">
      <div className="step-tabs" role="tablist" aria-label="Setup steps">
        {STEPS.map((s) => (
          <button
            key={s.id}
            type="button"
            role="tab"
            aria-selected={step === s.id}
            aria-label={`Step ${s.id}: ${s.title}`}
            data-done={s.id < (STEP_OF[stage] ?? 1) ? 'true' : undefined}
            className="step-tab"
            onClick={() => setStep(s.id)}
          >
            <span className="step-num">{s.id}</span>
            <span>{s.short}</span>
          </button>
        ))}
      </div>

      <div className="step-body">
        {step === 1 && (
          <div className="step">
            <h2>Load the area</h2>
            <p className="muted">Choose the KML boundary polygon for the search area.</p>
            <label className={`button primary${off ? ' off' : ''}`}>
              {setup.boundary_gps ? 'Load another KML' : 'Load KML'}
              <input type="file" accept=".kml" onChange={loadKml} disabled={off} />
            </label>
            {boundary && (
              <dl className="kv">
                <div><dt>Area</dt><dd>{hectares(boundary).toFixed(2)} ha</dd></div>
                <div><dt>Points</dt><dd>{boundary.length}</dd></div>
              </dl>
            )}
            {setup.boundary_gps && !boundary && (
              <p className="muted">Area loaded. Its position from the pad is calculated once a drone has a GPS fix.</p>
            )}
          </div>
        )}

        {step === 2 && (
          <div className="step">
            <h2>Make the plan</h2>
            <section className="group">
              <h3>Mission</h3>
              <div className="fields">
                <Field label="Strip overlap" unit="%" value={overlap} limits={[settings.strip_overlap_min_pct, 99]} disabled={off} onChange={edit('overlap')} />
                <Field label="Starting kits on X8" unit={'of ' + settings.kit_stock} step={1}
                  value={value('kits_per_load', settings.kits_per_load)} limits={[1, settings.kit_stock]}
                  disabled={off} onChange={edit('kits_per_load')} />
                {setting('fence_margin_m', 'Fence margin', 'm')}
                {setting('hover_limit_s', 'X8 hover limit', 's')}
                {setting('battery_low_pct', 'Battery reserve', '%')}
              </div>
            </section>
            {Object.entries(drones).map(([d, cfg]) => (
              <section key={d} className={`group drone-${d}`}>
                <h3 className="drone-title"><i className="dot" />{cfg.name}</h3>
                <div className="fields">
                  <Field label="Height" unit="m" value={value(`${d}.height_m`, cfg.height_m)} limits={settings.drone_limits.height_m} disabled={off} onChange={edit(`${d}.height_m`)} />
                  <Field label="Speed" unit="m/s" value={value(`${d}.speed_mps`, cfg.speed_mps)} limits={settings.drone_limits.speed_mps} disabled={off} onChange={edit(`${d}.speed_mps`)} />
                </div>
              </section>
            ))}
            <button type="button" className="button primary block" disabled={off || !setup.boundary_gps} onClick={makePlan}>
              {busy ? 'Working...' : 'Make plan'}
            </button>
          </div>
        )}

        {step === 3 && (
          <div className="step">
            <h2>Upload to the drones</h2>
            {plan ? (
              <dl className="kv">
                <div><dt>Starting kits</dt><dd>{plan.settings.kits_per_load} of {plan.settings.kit_stock}</dd></div>
                <div><dt>Strips</dt><dd>{plan.strips.length}</dd></div>
                <div><dt>Est. scan</dt><dd>{minutes(plan.estimate.total_scan_s)}</dd></div>
                <div>
                  <dt>Coverage</dt>
                  <dd className={plan.estimate.complete_coverage ? 'good' : 'warn'}>
                    {plan.estimate.complete_coverage ? 'Complete' : `${Math.ceil(plan.estimate.unseen_area_m2)} m² unseen`}
                  </dd>
                </div>
              </dl>
            ) : <p className="muted">Make the plan first before uploading.</p>}
            <button type="button" className="button primary block" disabled={off || !plan} onClick={() => act('upload')}>
              {busy ? 'Uploading...' : 'Upload plan'}
            </button>
          </div>
        )}

        {step === 4 && (
          <div className="step">
            <h2>Start the mission</h2>
            <ReadyList snap={snap} />
            <StarBorder active={!off && stage === 'Ready'} color="rgba(96, 174, 255, 0.9)">
              <button type="button" className="button primary block" disabled={off || stage !== 'Ready'} onClick={() => act('start')}>
                Start mission
              </button>
            </StarBorder>
            {!locked && stage !== 'Ready' && <p className="muted">Start unlocks when at least one scout is ready.</p>}
          </div>
        )}
      </div>

      {setup.error && <p className="notice danger" role="alert">{setup.error}</p>}
    </aside>
  );
}
