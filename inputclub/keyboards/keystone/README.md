# Keystone Fullsize and TKL

The [Kickstarter campaign][campaign] and [campaign mirror][story] describe
per-key Hall Effect input, multiple functions on one key, an analog-stick
mode, application control through HID-IO, and adaptive actuation. The
[Kickstarter FAQ][faq] says adaptive typing would be opt-in. The
[publisher's production page][status] points to the
[Kickstarter updates][updates]. Kickstarter's public update index exposes
the dates and titles, but the latest update body was unavailable during
this review.

## What the firmware supports

| Campaign feature | Firmware status |
| --- | --- |
| Calibrated Hall Effect scan on every populated key | Fullsize and TKL have separate electrical remaps and use ADC DMA and the SILO lookup table. |
| Adjustable depth and multiple actions | KLL can dispatch actions on downward and upward crossings or choose an action from the deepest travel of a completed press. |
| Host keyboard, media and system actions | Native USB HID reports. Implicit outputs from depth edges and completed-press intent bindings are emitted as balanced taps. |
| Analog gamepad and creative-app control | Requires a continuous-axis USB report or a compatible HID-IO host consumer. This implementation adds discrete KLL actions. |
| Adaptive typing | Personalization and profile persistence are pending. Sensor calibration accounts for idle drift and does not learn typing habits. |

The Hall sensor measures calibrated travel. Depth percentage uses
`KLLAnalogFullScale` from the base map as a reference. The supplied SILO
reference is 4000 lookup units. Check actual switch travel before choosing
thresholds near full scale.

A KLL map with a depth binding automatically starts full ADC analysis for
both Keystone variants. Stock digital-only maps keep the low-latency mode.
The regular digital actuation and release thresholds remain separate from
depth actions. A deep press can cross both a shallow and a deep binding in
the same scan. Each edge fires once per crossing. A steady hold does not
repeat it. These bindings use the calibrated travel signal and have no
separate per-binding hysteresis.

## Try deliberate shallow and deep actions

The [example layout](intent-demo.kll) replaces the physical Escape and F12
positions for this test. Escape chooses one action on release based on how
far you pressed it. It emits F13 for a peak between 30% and 75% and F14 for
a peak of at least 75%. F12 shows independent depth crossings. It emits F16
at 30%, F17 at 75%, and F18 when travel returns below 75%. Other factory keys
retain their mappings.

From either `fullsize` or `tkl`, build with the example:

```sh
intent_map=$(mktemp)
sed -e '/^S1 : U"Esc";$/d' -e '/^S13 : U"F12";$/d' scancode_map.kll > "$intent_map"
cat ../intent-demo.kll >> "$intent_map"
KLL_BASEMAP="$intent_map" cargo make bin-dfu-release
rm "$intent_map"
```

Use a USB report capture to verify a shallow press, a slow full press and
return, a fast full press, and a long hold. Confirm Escape emits only one
tap on release and F12 emits the separate crossing reports. Repeat with multiple keys held
and verify the release reports. This checks the path from calibrated
samples through KLL into USB. Physical qualification of both board
variants is pending.

[campaign]: https://www.kickstarter.com/projects/lekashman/keystone-the-future-of-mechanical-keyboards
[story]: https://www.indiegogo.com/en/projects/andrewlekashman/keystone-the-future-of-mechanical-keyboards
[faq]: https://www.kickstarter.com/projects/lekashman/keystone-the-future-of-mechanical-keyboards/faqs
[updates]: https://www.kickstarter.com/projects/lekashman/keystone-the-future-of-mechanical-keyboards/posts
[status]: https://kono.store/pages/weekly-update
