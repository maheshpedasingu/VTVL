# Phase 8d walkthrough: how good is the landing, really?

## 1. The question

The landing guidance works, but is it efficient? Rocket landing has a famous optimal answer, and
there is a published way to compute it fast enough for flight (it flew on Masten's Xombie rocket in
2013 as JPL's G-FOLD). This phase computed that optimum for our vehicle, compared it with what we
fly, and tested whether a flight version (model predictive control, MPC) would be worth building.

## 2. The optimal landing, by hand

Fall from rest, engine off; then brake. Every second the engine fights gravity costs propellant
(the "gravity loss"), so the cheapest landing burns as late and as hard as possible: coast, then
full thrust, timed to reach zero speed exactly at the ground. Meditch proved this in 1964 for the
Moon. With an engine that cannot throttle below 40 % once lit, the answer becomes "minimum thrust,
then full thrust", one switch.

## 3. The optimal landing, by computer (convex optimisation)

In 3-D the problem has an awkward constraint: thrust must be *at least* the minimum, a hole in
the middle of the allowed set, which makes it non-convex (hard). Açıkmeşe and Ploen's trick: allow
any thrust up to a slack variable sigma and bound sigma instead; they proved the optimum never uses
the extra freedom. With z = ln(mass) the rest becomes convex too. A convex problem has one optimum
and fast, reliable solvers.

We had no cone solver offline, so the round thrust cone is cut into 135 flat faces (like a
cut gem) and the problem solved as a linear programme. Checking afterwards shows the faces add only
0.07 % of thrust.

How do we know it's right? The 1-D case has an exact answer (two unknown burn times, found by root
finding); the optimiser agrees to 0.1 %. Its plans, flown by a separate integrator, land within 5 cm.

## 4. What it found

- From the same apogee, the optimum uses **39 % less** propellant than our guidance. But most of
  that is deliberate margin: the slow last 5 m (a quarter of the landing propellant), a design
  throttle of 70 % (30 % kept for corrections), and an early ignition.
- Turning the optimum into a flight controller (re-solving it every 0.5 s: MPC) was hard. It first
  crashed in every way an MPC can: it ignored the engine's start-up, planned at the thrust limits so
  feedback had nothing left, and made its problem impossible to solve near the end. After fixing
  each, it saved only **2.8 %** on one computer and **cost 4 % more** on another (the solver's
  round-off differs, and re-planning amplifies it), and it **crashed** when the engine was 10 % weaker
  than it thought, where our simple guidance landed every time.
- The bigger, cheaper win was hiding in plain sight: a shorter, slightly faster final descent
  (3 m instead of 5 m) saves **10-15 %**, and the full 6-DoF simulation lands within limits in every
  run.

## 5. The engineering lessons

- Optimal is not robust. An optimum uses every limit; real systems need margins for feedback.
- Measure before building: a few days of research avoided adding an embedded solver to the flight
  software for a gain that was not even reliable.
- Run the tests on every platform: the Windows run is what showed the MPC's result was not
  reproducible across machines.
- Check the simple knobs first (here, the terminal phase).

## 6. Try it

```powershell
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing.toml --out runs\landing
cd python; python -m vtvl.pdg_evaluation ..\runs\landing; cd ..
```
