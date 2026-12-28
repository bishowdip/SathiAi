# Delivery robot

A small robot that brings a parcel to a door by itself, like Yandex's delivery robots. It's the project of
Group 8 in the module ST6058CEM Intelligent Agents.

You order on a web page and get a PIN. The robot drives there on its own map, waits for people on the way,
and opens its box only for the right PIN.

**Today there is a plan. Nothing of it is built yet.**

| Read this | To find out |
| --- | --- |
| [The plan](delivery-robot.md) | How Yandex's robot works, what we build, with which parts, and in which order |
| [PROGRESS.md](PROGRESS.md) | What is finished, what comes next, and who does it in which branch |

## Work on your own branch

Every piece of work has a branch of its own, and [PROGRESS.md](PROGRESS.md) lists their names. To begin
one, for example `street-world`:

```
git switch bishowdip
git pull
git switch -c street-world
```

Write your name beside that branch in PROGRESS.md. When something works, save it and send it to GitHub:

```
git add -A
git commit -m "Add the crossing"
git push -u origin street-world
```

When the whole piece works, open a pull request on GitHub, and let someone else of the group look at it.

This repository is public. Keep photos and videos of people out of it, and passwords too.
