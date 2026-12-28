{ ... }:
{
  # The Linux build sandbox has no multicast-capable interface, so the LCM loopback tests only run under plain `cargo test`.
  tests.skip = [ "lcm::multicast::loopback_tests" ];
}
