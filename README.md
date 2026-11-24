# ruvion-protocol

The Ruvion robot host protocol: how a host (AI policy, tool, gamepad) and a
robot talk over UDP, and the rules both sides keep.

- **Specification:** [`docs/protocol.md`](docs/protocol.md) (German) — byte layouts,
  state machine, drive services, versioning.
- **Rust crate:** wire format, session state machine, drive-service desk, session
  config and client core are `no_std` and allocation-free, so a robot firmware
  uses the same code a host does. The blocking UDP client `host::Robot` needs the
  `std` feature (default).

```toml
# host
ruvion-protocol = { git = "https://github.com/RuvionRobotics/ruvion-protocol", tag = "v1.0.0" }
# robot firmware
ruvion-protocol = { git = "https://github.com/RuvionRobotics/ruvion-protocol", tag = "v1.0.0", default-features = false }
```

## Versions

The protocol is `MAJOR.MINOR`. MAJOR is the version byte in every datagram's
header and changes only when an existing message changes; MINOR counts additions
that break nobody (new messages, values, capability bits). A robot reports its
version and capabilities in INFO. This crate's version follows the protocol:
`1.0.x` implements protocol 1.0. See §0 of the specification.

```sh
cargo test                                                       # host
cargo build --no-default-features --target thumbv7em-none-eabihf # no_std
```

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option. Use, change and redistribute it for any purpose, including
commercially — keep the copyright notice and, under Apache-2.0, the
[NOTICE](NOTICE) crediting Ruvion Robotics.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.
