# Fleet Learning Control Layer using Swarm Robotics (NARP)

Alloy Robotics x OpenAI Physical AI Hackathon, Sat 5 Dec 2026
Naren, Ak, Ruhan, Prajiet

**Status:** problem framing. No final idea chosen, nothing built yet.

## Problem

A fleet or factory runs many different robots under one central "brain".
Each robot has its own identity, data, parameters and history.
Lessons should move between robots safely.

Open question: does "robots are separated" mean separate data and state (current assumption), or physical/network isolation?

## What organisers asked for (from team conversations with OpenAI, Cloudflare, Alloy, Antioch)

- Use Alloy: record telemetry, then improve robot behaviour by setting parameters from that data
- Make it clear all robots are separated
- Mention different form factors only in passing
- A brain for a multi-robot system
- Integrate Antioch for simulation

## What already exists (do not rebuild)

- Alloy: plain English rules over past and future missions, fleet comparisons, investigation agents
- VDA 5050 and Open-RMF: orders, status, traffic
- LLM task allocation and failure recovery for mixed robot teams: active research

## The gap

Chain: observe, diagnose, change, verify, spread

The last three look weakest (our inference, not proven):

1. Diagnosis to parameter: who decides what to change, and by how much?
2. Verify: does the fix work, and what does it break?
3. Transfer: does robot A's lesson apply to robot B?
4. Rollout: one robot first, then more, or roll back
5. Memory: which parameter version is each robot on, and why?

In short: CI/CD for robot behaviour.

## Components

| Piece | Role |
|---|---|
| Alloy | Telemetry, history, evidence |
| Antioch | Testing changes in simulation |
| Brain | Decides which robot gets which change |
| Per-robot state | Identity, parameters, permissions, lineage |

## Technical options

- Parameter search with Bayesian optimisation or CEM (default)
- PPO only if a working training setup already exists
- GRPO skipped: mainly for LLM training
- ML model to predict whether a fix transfers
- Event schema, lineage and versioning
- LLM explains and proposes; nothing reaches a robot without passing a test

## Alloy integration

- MCAP uploads supported
- `alloy-sdk` Python package for upload and SQL queries
- MCP server for coding agents such as Codex
- Docs: https://docs.usealloy.ai

## Checks before choosing an idea (by 12:00)

- [ ] One MCAP file with a robot ID uploads to Alloy and comes back by query
- [ ] Antioch runs two or more robots, or parallel runs (unverified)
- [ ] Changing one parameter visibly changes success rate
- [ ] One simulation run is timed

If only parallel separate runs work, say so in the demo.

## Idea filter

- Would a robotics insider say "huh, true"?
- Can a judge break something live?
- Is there real engineering beyond API calls?
- Does it run live, first try, in under 3 minutes?
- Does a thin version work by 2pm?
- Does it log runs into Alloy?

Candidate demo moment: one robot fails, and a different robot avoids that failure.

## Judging

- Video round (top 10): Fun, Problem worth solving, Degree of difficulty
- Finals: those three plus Live demo, equal weights, /40
- Best Use of Alloy: log and compare runs in Alloy
- Best Use of Antioch: full sense-think-act loop, training or evaluating policies

## Team

- AI / ML / Data engineer: instrumentation, evals, data, Alloy
- Robotics engineer: simulation, robot behaviour
- Confirm: rules require teams of 4 to 6

## Submission (hard cutoff 6:30pm)

- [ ] Repo link
- [ ] 3 minute unlisted YouTube video
- [ ] Slides (optional)
- [ ] Every builder fills in the form
- [ ] Mocked parts labelled in product and README
- [ ] AI tools listed below

## AI tools used

- Claude (research and planning)
- Add others as used

## Mocked components

- None yet (nothing built)
