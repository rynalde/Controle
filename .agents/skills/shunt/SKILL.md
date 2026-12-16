---
name: shunt
description: >-
  Run and manage the shunt LLM gateway (shunt.toml) for routing Anthropic Messages
  requests to OpenCode Zen and DeepSeek models, or invoke the opencode CLI directly
  with the DeepSeek V4.1 Flash (1214) model (opencode/deepseek-v4.1-flash-free).
---

# shunt & OpenCode DeepSeek Skill

Use this skill when you need to:
- Delegate a prompt or coding task to DeepSeek V4.1 Flash (1214) via `opencode` CLI (`opencode/deepseek-v4.1-flash-free`).
- Validate, start, or verify the local `shunt` gateway (`shunt.toml`) to route Claude Code or Anthropic-Messages requests to OpenCode Zen or DeepSeek.

## 1. Run DeepSeek 1214 via OpenCode CLI

`opencode.json` in the repo root sets `opencode/deepseek-v4.1-flash-free` as the default model, and `opencode` is symlinked at `~/.local/bin/opencode`.

Run a single prompt non-interactively:

```bash
opencode run -m opencode/deepseek-v4.1-flash-free "Your prompt here"
```

Useful flags:
- `--format json` for machine-readable output
- `--file <path>` to attach a file
- `--archived` to keep scripted runs out of the interactive session list
- `opencode models` to list available models

### Running from Antigravity / `/swarm` workers

`opencode run` writes to `~/.local/share/opencode` and requires outbound network access to OpenCode Zen, so it runs outside the terminal sandbox (`BypassSandbox: true`).

To keep Antigravity's **Always Allow** prefix matching (`opencode run ...`) working across workers without re-prompting:
- Invoke `opencode run` directly (`opencode` is on `PATH` at `~/.local/bin/opencode`) — do not prefix with `env`, `~`, or variable assignments.
- Do not chain `opencode run` with `&&`, `;`, `||`, or `|`, and avoid `$(...)`, backticks, or `$VAR` expansions in the command line.
- Pass file context with literal `--file <path>` flags instead of `$(cat ...)`.
- Before launching a `/swarm` that delegates to `opencode`, pre-approve `opencode run` once with **Always Allow** in the main conversation so parallel workers do not time out waiting for interactive approval.

## 2. Run the `shunt` Gateway

`shunt.toml` at the repo root configures three upstreams:
- `anthropic`: default passthrough for unrouted `claude-*` models
- `opencode`: OpenCode Zen (`deepseek-v4.1-flash-free`), reads `OPENCODE_API_KEY`
- `deepseek`: DeepSeek Anthropic-compatible API (`deepseek-v4-pro`, `deepseek-v4-flash`), reads `DEEPSEEK_API_KEY`

Validate configuration:

```bash
shunt check --config shunt.toml
```

Export the API key(s) for the upstream(s) you plan to use and start the gateway (listens on `127.0.0.1:3001` by default):

```bash
export OPENCODE_API_KEY='...'
# export DEEPSEEK_API_KEY='...'
shunt run --config shunt.toml
```

Check liveness and resolved routes:

```bash
curl -sS http://127.0.0.1:3001/health
curl -sS http://127.0.0.1:3001/routes
```

## 3. Connect Claude Code to `shunt`

From the shell where you launch Claude Code:

```bash
export ANTHROPIC_BASE_URL=http://127.0.0.1:3001
export ANTHROPIC_AUTH_TOKEN=local-dummy
export ANTHROPIC_CUSTOM_MODEL_OPTION=deepseek-v4.1-flash-free
claude
```

Test a routed message with `curl`:

```bash
curl -sS http://127.0.0.1:3001/v1/messages \
  -H 'anthropic-version: 2023-06-01' \
  -H 'content-type: application/json' \
  -d '{"model":"deepseek-v4.1-flash-free","max_tokens":32,"messages":[{"role":"user","content":"Reply with OK."}]}'
```

## Notes

- Never commit API keys to `shunt.toml`; `shunt` reads them from `OPENCODE_API_KEY` and `DEEPSEEK_API_KEY` at request time.
- Editing `shunt.toml` while `shunt run` is active hot-reloads the routing table automatically.
- Upstream project docs: <https://github.com/pleaseai/shunt>
