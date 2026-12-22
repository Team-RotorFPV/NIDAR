import HoldConfirm from './HoldConfirm.jsx';

/** A button that stays visible when it cannot be used. It says why on hover, and the GCS answers with the reason on a click. */
export function Do({ why = [], children, className = 'button sm', ...rest }) {
  const text = why.join(', ');
  return (
    <button type="button" className={className} aria-disabled={text ? true : undefined} title={text || undefined} {...rest}>
      {children}
    </button>
  );
}

export const isPaused = (snap, d) => Boolean(snap.drones[d].paused);

/** For the whole mission, in the top bar. */
export function MissionControls({ snap, lost, act }) {
  const drones = Object.keys(snap.drones);
  const why = snap.blocked ?? {};
  if (snap.stage === 'Done') {
    return (
      <div className="emergency">
        <Do className="button" why={why.continue} disabled={lost} onClick={() => act('continue')}>Continue mission</Do>
        <HoldConfirm holdTime={1000} doneLabel="Restarting" className="calm" onHold={() => act('new_mission')}>
          Hold to restart mission
        </HoldConfirm>
      </div>
    );
  }
  const missing = drones.filter((d) => snap.drones[d].lost);
  if (missing.length && why.new_mission?.length === 0) {
    // The mission would only end when the battery of the lost drone must be empty
    return (
      <div className="emergency">
        <HoldConfirm holdTime={2000} doneLabel="Restarting" className="calm" onHold={() => act('new_mission')}>
          {`Drone ${missing.join(', ')} is on the ground: hold to restart mission`}
        </HoldConfirm>
      </div>
    );
  }
  const running = snap.stage === 'Running';
  const canPause = drones.some((d) => why.pause?.[d]?.length === 0);
  return (
    <div className="emergency">
      {running && canPause && <button type="button" className="button" disabled={lost} onClick={() => act('pause')}>Pause all</button>}
      {running && drones.some((d) => isPaused(snap, d)) && (
        <button type="button" className="button primary" disabled={lost} onClick={() => act('resume')}>Resume all</button>
      )}
      <button type="button" className="button" onClick={() => act('return_all')}>Return all</button>
      <HoldConfirm holdTime={2000} doneLabel="Landing all" onHold={() => act('land_all')}>
        Hold to land all
      </HoldConfirm>
    </div>
  );
}

/** For one drone, on its card. */
export function DroneControls({ d, snap, lost, act }) {
  const why = snap.blocked;
  if (!why?.pause || !['Running', 'Done'].includes(snap.stage)) return null;
  const go = (action, more) => ({ disabled: lost, onClick: () => act(action, { drone: d, ...more }) });
  return (
    <div className="drone-actions">
      {isPaused(snap, d)
        ? <Do className="button primary sm" why={why.resume[d]} {...go('resume')}>Resume</Do>
        : <Do why={why.pause[d]} {...go('pause')}>Pause</Do>}
      <Do why={why.land[d]} {...go('pause', { land: true })}>Bring home</Do>
      <Do why={why.restart[d]} {...go('restart')}>Restart</Do>
    </div>
  );
}
