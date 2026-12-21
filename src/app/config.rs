// Parsed command line: one or more endpoints and an optional --replay file
#[derive(Debug, Clone, PartialEq)]
pub struct CliArgs {
    pub endpoints: Vec<String>,
    pub replay: Option<String>,
}

// Single-endpoint default: listen for PX4's default GCS stream.
pub const DEFAULT_ENDPOINT: &str = "udpin:0.0.0.0:14550";

// CLI: zero or more endpoint positional args, optional --replay <file>.
// Flags (tokens starting with '-') are never treated as endpoints, so
// `gcs udpout:h:1 udpout:h:2 --replay f.jsonl` opens two live links.
pub fn parse_cli(args: impl IntoIterator<Item = String>) -> CliArgs {
    let mut endpoints: Vec<String> = Vec::new();
    let mut replay: Option<String> = None;
    let mut iter = args.into_iter().skip(1);
    while let Some(arg) = iter.next() {
        if arg == "--replay" {
            replay = iter.next().filter(|v| !v.is_empty());
        } else if let Some(file) = arg.strip_prefix("--replay=") {
            if !file.is_empty() {
                replay = Some(file.to_string());
            }
        } else if !arg.is_empty() && !arg.starts_with('-') {
            endpoints.push(arg);
        }
    }
    if endpoints.is_empty() {
        endpoints.push(DEFAULT_ENDPOINT.to_string());
    }
    CliArgs { endpoints, replay }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn endpoints_from(args: impl IntoIterator<Item = String>) -> Vec<String> {
        parse_cli(args).endpoints
    }

    #[test]
    fn endpoint_defaults_and_cli_override() {
        assert_eq!(endpoints_from(["gcs".into()]), vec!["udpin:0.0.0.0:14550"]);
        assert_eq!(
            endpoints_from(["gcs".into(), "udpout:127.0.0.1:18570".into()]),
            vec!["udpout:127.0.0.1:18570"]
        );
        // Every positional token becomes its own endpoint (multi-link ready)
        assert_eq!(
            endpoints_from([
                "gcs".into(),
                "udpout:127.0.0.1:1".into(),
                "udpout:127.0.0.1:2".into()
            ]),
            vec!["udpout:127.0.0.1:1", "udpout:127.0.0.1:2"]
        );
        // Flag-like tokens are not endpoints
        assert_eq!(
            endpoints_from(["gcs".into(), "--help".into()]),
            vec!["udpin:0.0.0.0:14550"]
        );
        assert_eq!(
            endpoints_from(["gcs".into(), "".into()]),
            vec!["udpin:0.0.0.0:14550"]
        );
    }

    #[test]
    fn parse_cli_handles_replay_and_endpoints() {
        assert_eq!(
            parse_cli(["gcs".into()]),
            CliArgs {
                endpoints: vec!["udpin:0.0.0.0:14550".into()],
                replay: None
            }
        );
        assert_eq!(
            parse_cli(["gcs".into(), "udpout:1.2.3.4:1".into()]),
            CliArgs {
                endpoints: vec!["udpout:1.2.3.4:1".into()],
                replay: None
            }
        );
        assert_eq!(
            parse_cli([
                "gcs".into(),
                "--replay".into(),
                "samples/flight-sample.jsonl".into()
            ]),
            CliArgs {
                endpoints: vec!["udpin:0.0.0.0:14550".into()],
                replay: Some("samples/flight-sample.jsonl".into())
            }
        );
        // Endpoints and replay together
        assert_eq!(
            parse_cli([
                "gcs".into(),
                "udpout:127.0.0.1:18570".into(),
                "udpout:127.0.0.1:18571".into(),
                "--replay".into(),
                "a.jsonl".into()
            ]),
            CliArgs {
                endpoints: vec![
                    "udpout:127.0.0.1:18570".into(),
                    "udpout:127.0.0.1:18571".into()
                ],
                replay: Some("a.jsonl".into())
            }
        );
        // --replay= form
        assert_eq!(
            parse_cli(["gcs".into(), "--replay=b.jsonl".into()]),
            CliArgs {
                endpoints: vec!["udpin:0.0.0.0:14550".into()],
                replay: Some("b.jsonl".into())
            }
        );
        // --replay with missing file value
        assert_eq!(
            parse_cli(["gcs".into(), "--replay".into()]),
            CliArgs {
                endpoints: vec!["udpin:0.0.0.0:14550".into()],
                replay: None
            }
        );
    }
}
