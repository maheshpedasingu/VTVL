# Phase 10c walkthrough: watching a flight as it happens

## 1. Run it

```powershell
cd python
python -m vtvl.live ..\config\scenarios\guided_landing.toml
```

The browser opens; the run starts when the page connects, and you watch it at real speed (45 s for
the landing). Options: `--speed 0.5` (slow motion) or `--speed 5`; `--out ..\runs\live1` to keep the
usual files as well; `--fsw-process ..\build\windows-msvc\Release\vtvl_fsw.exe` to fly with the
flight software as its own program. Ctrl+C in the terminal stops it.

## 2. Three programs in a row

1. `vtvl_sim ... --stream` simulates as always, and also prints each logged sample as one line of
   JSON (a "stream"). It does not know or care who reads it.
2. `python -m vtvl.live` reads those lines and holds each one until its moment comes at the chosen
   speed, then passes it on.
3. The browser receives them through **Server-Sent Events**: an HTTP request whose answer never
   ends, the server adding a message whenever it has one. The browser's `EventSource` does the rest.

## 3. How can slowing down not change the result?

The bridge slows the simulation down without telling it anything: while the bridge waits, it stops
reading, the pipe between the programs fills up (it holds a few kilobytes), and the operating system
makes the simulator wait at its next `write`. The simulator's arithmetic is the same whether it
waits or not, and nothing ever flows back to it. The tests check this the strict way: the files of
a streamed, slowed-down run are byte-for-byte the same as those of a plain run.

## 4. Why each sample is 20 ms late

Navigation runs at 100 Hz, the samples at 50 Hz, and within one simulator step the navigation
estimate can be recorded just after the sample. So the simulator holds each sample until the next
one (20 ms of simulated time later): by then the estimate for that instant is known, and the
stream carries exactly what the replay file will. You cannot see a 20 ms delay; you could see a
ghost that disagrees with the replay.

## 5. Check list (please run once)

1. `guided_landing` at 1x: the flight plays in real time; the events list grows as it goes; at the
   end the title says "live run ended, now a replay" and the verdict turns green.
2. During the flight press pause, scrub back to the liftoff, then "follow live": the view jumps back
   to the present.
3. Reload the page in the middle of a run: the page shows the run from the start and catches up.
4. `--speed 5`: about 9 s for the landing.
5. `--out ..\runs\live1`, then `python -m vtvl.viewer ..\runs\live1`: the replay of the run you watched.
