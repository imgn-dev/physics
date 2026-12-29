# physics

A 2D real-time rigid-body physics engine for Java, without dependencies. It requires Java 25 or later.

## Documentation

- [Guide](https://imgn.dev/physics/): how to set it up and use it, with examples.
- [API documentation](https://imgn.dev/physics/api/latest/): the Javadoc of the latest release, or of
  [every released version](https://imgn.dev/physics/api/).

## Maven coordinates

```xml
<dependency>
  <groupId>be.imgn.physics</groupId>
  <artifactId>physics</artifactId>
  <version>${physics.version}</version>
</dependency>
```

## Demo

A Java2D viewer that shows the engine at work, in `demo`.

## Benchmarks

JMH benchmarks of full scenes, and their results: see [benchmarks](benchmarks/README.md).

## Releasing

Run the Release workflow in GitHub Actions, or release from your own machine with
`scripts/release.sh <releaseVersion> <nextVersion>`. Add `--dry-run` to try everything but the upload.
`scripts/publish.sh` sets up the signing key and the secrets of the repository the first time, and then starts the
workflow. Either way, nothing becomes public until you press Publish in the
[Central portal](https://central.sonatype.com/publishing/deployments).

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
