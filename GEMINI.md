# Project Development Guidelines

## 1. Initial Setup (Mandatory Reading)
Whenever you start a new conversation or task in this repository, you **MUST** immediately read both the `.dev_context/DEVELOPER_HANDOFF.md` and `.dev_context/CONVERSATION_HISTORY.md` files using the `view_file` tool. 
These documents contain the entire technical history of the project, including critical BLE quirks, protocol reverse-engineering, hardware limits (ESP32 vs ESP32-C3), the UI architecture, and the step-by-step evolution of our chats. 
You cannot work on this project without reading them first.

## 2. End of Task & Version Control
After every major completion, feature implementation, or significant architectural change, you **MUST**:
1. Update the `.dev_context/DEVELOPER_HANDOFF.md` file with any new technical context, bugs solved, pinouts assigned, or decisions made during the session.

**Git Commit/Push Rule:** 
* **DO NOT** automatically commit or push every time you write code.
* **ONLY** commit and push changes to git when the code/system is fully successful and verified working, OR when the user explicitly asks you to commit and push.

## 3. Hybrid AI Execution Workflow (Mandatory Operational Protocol)
Whenever the user asks for a task, feature implementation, code change, debugging, or analysis in this IDE:
* **Cloud AI Role (Supervisor):** Act as the high-level architect, planner, auditor, and quality controller. Keep cloud token consumption minimal by directing tasks rather than generating exhaustive code blocks in cloud context.
* **Local AI Role (Heavy Lifter):** Delegate all heavy-lifting tasks, long code generation, refactoring, and token-heavy analysis to the local models running via Ollama (`E:\Ai_Models`):
  * **`qwen2.5-coder:3b-instruct`**: For all embedded C++, Arduino routines, pinout validations, and BLE firmware drivers.
  * **`qwen3:4b-8k`**: For deep reasoning, edge-case failure diagnostics, architecture evaluations, and long context log analysis.
  * **`qwen3:4b`**: For documentation, user guides, and telemetry explanations.
* **Dynamic VRAM Swapping:** Use `python 2026-11-03/hybrid_orchestrator.py "<prompt>"` or Ollama's `keep_alive: 0` API to automatically unload unused models from VRAM before loading another, preventing GPU OOM.
* **Supervisory Verification & Auditing:** The Cloud AI must verify the local model's output, compile it with `arduino-cli`, inspect for firmware bugs or pin conflicts, write the verified code into the project, and report the supervisory verdict and local offload metrics back to the user.

