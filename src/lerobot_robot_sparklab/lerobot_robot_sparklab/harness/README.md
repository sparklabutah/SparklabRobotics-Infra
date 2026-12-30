# Policy harness

Use the harness to send tasks or goals to a [live rollout](../rollout/README.md).
The rollout owns the model and arm commands. Restarting the UI leaves the
policy running.

## Running it

Start [YAM without teleop](../../../../README.md#start-the-lab-rig) with an
operator present. In two separate [client terminals](../../../../README.md#client-terminal),
run the policy first, then the harness.

```bash
./scripts/rollout.sh --mode=live --start-held=true
./scripts/harness.sh
```

Open http://127.0.0.1:8099/. Set `HARNESS_PORT` to change the port.

| Option | Behavior |
|---|---|
| `--agent scripted` | Default fixed sequence, no API key |
| `--agent gemini` | Requires `google-genai`, `GOOGLE_API_KEY` and `HARNESS_MODEL` |
| `--agent none` | Manual UI and API only |

**Send task to VLA** can start motion immediately. **Send task to reasoning
agent** lets the agent select successive tasks. **Reset & park home** stops
the agent and requests the home motion. The operator controls parking.

## HTTP API

Read state and frames without sending commands.

```bash
curl -fsS http://127.0.0.1:8099/api/state
curl -fsS http://127.0.0.1:8099/api/frame/top -o top.jpg
```

| POST endpoint | Example JSON | Accepted commands |
|---|---|---|
| `/api/task` | `{"task":"pick up the marker"}` | Send a policy instruction |
| `/api/goal` | `{"goal":"clear the table"}` | Set the agent goal |
| `/api/cmd` | `{"cmd":"pause"}` | `pause`, `resume`, `reset`, `park`, `home` |
| `/api/agent` | `{"action":"step"}` | `start`, `stop`, `step` |

[server.py](server.py) handles HTTP and ROS. [agents.py](agents.py)
implements the scripted and Gemini agents.
