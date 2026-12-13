# Infinity ErgoDox MK20 port

The RTIC and RMK images use the production matrix and local-hand base maps
from [kiibohd/controller](https://github.com/kiibohd/controller/tree/master/Scan/Infinity_Ergodox).
An image for each hand runs that PCB as a standalone USB half.
Build the left-hand profile by default and add `--features right` for the
right hand. Both preserve their factory USB identity. The UART split link,
LCD, IS31FL3731 lighting, lock indicators, and factory function/numpad
layers are pending.

Follow the [shared K-Type build and qualification procedure](../k-type/README.md),
substituting this keyboard's crate names. Both variants link applications
at `0x2000` and reserve the last 2 KiB for the Rust recovery loader.
Persistent Vial remapping and keyboard hardware testing are pending.
