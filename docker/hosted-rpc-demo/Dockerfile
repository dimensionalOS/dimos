# Minimal image for running `dimos host` and `demo-hosted-rpc` in Docker Compose.
# Build from the repo root via:
#   docker compose -f docker/hosted-rpc-demo/compose.yaml up --build
FROM python:3.12-slim

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    curl \
    libgl1 \
    libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

RUN curl -LsSf https://astral.sh/uv/install.sh | sh
ENV PATH="/root/.local/bin:${PATH}"

WORKDIR /app

# Install Python dependencies first so code edits reuse the dependency layer.
COPY pyproject.toml uv.lock README.md setup.py default.env ./
RUN --mount=type=cache,target=/root/.cache/uv \
    uv sync --frozen --no-install-project --no-default-groups --python 3.12

COPY dimos ./dimos
RUN --mount=type=cache,target=/root/.cache/uv \
    uv sync --frozen --no-default-groups --python 3.12

ENV PATH="/app/.venv/bin:${PATH}" \
    XDG_CONFIG_HOME=/tmp/dimos-config \
    XDG_STATE_HOME=/tmp/dimos-state \
    XDG_RUNTIME_DIR=/tmp/dimos-runtime \
    GIT_PYTHON_REFRESH=quiet \
    VIEWER=none \
    PYTHONUNBUFFERED=1

RUN mkdir -p /tmp/dimos-config /tmp/dimos-state /tmp/dimos-runtime
