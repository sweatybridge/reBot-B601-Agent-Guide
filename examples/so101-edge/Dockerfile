# syntax=docker/dockerfile:1
#
# Build and test the `so101-edge` binary (uses Rust 1.92 / edition 2024 for hebbian-so101).
#
#   docker build --target test examples/so101-edge
#   docker build --target runtime -t so101-edge:local examples/so101-edge
#   docker run --rm -p 8082:8082 so101-edge:local serve --mock --allow-no-token --allow-execute

ARG RUST_VERSION=1.92

FROM rust:${RUST_VERSION}-slim-bookworm AS build
RUN apt-get update && apt-get install -y --no-install-recommends \
      git ca-certificates pkg-config libudev-dev \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /src
COPY Cargo.toml ./
COPY src ./src
RUN cargo build --release

FROM build AS test
RUN cargo test --release

FROM debian:bookworm-slim AS runtime
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates libudev1 \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /src/target/release/so101-edge /usr/local/bin/so101-edge
EXPOSE 8082
ENTRYPOINT ["/usr/local/bin/so101-edge"]
