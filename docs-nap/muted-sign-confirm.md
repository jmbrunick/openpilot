# Muted-screen speed-sign Confirm (branch ev-muted-sign-confirm)

**Depends on #445** (ev-speed-sign-autoconfirm). Stacked on it; the PR targets ev-alpha.

## What it does

While the onroad screen is muted (NAP Screen Muting) and a speed-sign Yes/No prompt is open, the muted screen
shows that prompt in the center: a "SIGN <mph>" plate with **one large Confirm button** under it.

- **Confirm = Yes.** It uses the same entry as the normal HUD Yes, `speedsignd/mcu_prompt.answer_prompt(seq, True)`,
  with the prompt's read-time seq, way and heading. It is answered once per prompt.
- **No No or Temp buttons on the muted screen.** To say No or Temp, the driver taps anywhere else: that wakes the
  screen as today, and the normal Yes/No/Temp prompt is there, unchanged.
- **Unanswered:** speedsignd's 20 s timeout closes the prompt, so this one disappears with no action, as today.
- **A Confirm tap is only a Confirm.** It does not wake the muted screen (the awake timer is not restarted), and
  nothing underneath gets the press or the finger-up.
- **Taps outside Confirm behave as today** (wake the screen).
- **Alerts take priority.** While an alert is on screen the prompt and Confirm are hidden and cannot be tapped.
- **Brightness** follows the #444 muted-icon brightness (`brighten_color`), so it is dim at night and brighter in
  daylight. The backlight logic is untouched.

## Param

| Param | Type | Default | Meaning |
|---|---|---|---|
| NAPMutedSignConfirm | BOOL | 1 | Show the centered prompt with one large Confirm on the muted screen. 0 = muted screen as today. |

## Code

- New module `openpilot/selfdrive/nap/muted_sign_confirm/prompt.py`: layout, prompt state, tap handling, drawing.
- One hook in `openpilot/selfdrive/nap/screen_muting/muted_view.py`:
  - `render()`: after the alert is drawn, draw the prompt + Confirm when allowed; remember whether it was on screen
    last muted frame.
  - `on_tap()` / `consume_release()`: a press that went down on the drawn Confirm is a Confirm (answered, swallowed).
- The road views (3X, comma four) are not changed. They call `on_tap()` without a position, so the module reads the
  press position from `gui_app.mouse_events`.
- The prompt state comes from the same `LiveSignView` + `AnswerGate` the normal HUD uses, so a prompt answered on
  either screen is hidden on both. The muted module does not call `sync_hud_prompt` (the normal HUD publishes that;
  while muted it is not drawn, and publishing "hidden" would clear the open prompt).

## Tests

`openpilot/selfdrive/nap/muted_sign_confirm/tests/test_muted_sign_confirm.py` (registered in tests.yaml):
Confirm = Yes once with the read-time snapshot; only CONFIRM is drawn (no No/Temp/Yes); Confirm press does not wake
and its release is swallowed; taps elsewhere wake as today; unanswered timeout hides with no action; alert hides it;
param off restores today's muted screen; new prompt after a Confirm shows again; hook only in muted_view; the normal
prompt still has Yes/No/Temp.
