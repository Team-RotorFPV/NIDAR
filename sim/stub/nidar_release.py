"""Simulation only. Takes the place of the stepper motor that turns the kit spool."""


def release_one() -> None:
    print("SIMULATION: spool turned, one kit dropped", flush=True)
