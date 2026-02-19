# AXP2101 External Component for ESPHome

Custom ESPHome external component for the AXP2101 PMU (Waveshare WS-S3-AMOLED-1.75 profile).

## Repository Layout

- `components/axp2101/` contains the external component implementation.

## Install in ESPHome YAML

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/cptkirki/AXP2101_WS-AMOLED-1.75
      ref: v1.0.0
    components: [axp2101]
```

Then configure the component:

```yaml
axp2101:
  id: axp2101_component
  model: WS-S3AMOLED175
  address: 0x34
  i2c_id: bus_a
  update_interval: 1100ms
```

## Release Workflow

1. Create a GitHub repository, e.g. `cptkirki/AXP2101_WS-AMOLED-1.75`.
2. Push this folder as repository root.
3. Create and push a tag, e.g. `v1.0.0`.
4. In project YAML, pin `external_components.source.ref` to the release tag.

## Notes

- This component is intended to be consumed via ESPHome `external_components`.
- Keep `ref` pinned to a tag for reproducible builds.
