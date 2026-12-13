# WhiteFox MK20 port

The RTIC and RMK images use the production matrix wiring and TrueFox base
map from [kiibohd/controller](https://github.com/kiibohd/controller/tree/master/Scan/WhiteFox).
Both use USB VID:PID `308f:000a` and target the MK20DX256VLH7. Other plate
layouts and the factory Fn layer, lock indicators, and IS31FL3731 lighting
are pending.

Follow the [shared K-Type build and qualification procedure](../k-type/README.md),
substituting this keyboard's crate names. Both variants link applications
at `0x2000` and reserve the last 2 KiB for the Rust recovery loader.
Persistent Vial remapping and keyboard hardware testing are pending.
