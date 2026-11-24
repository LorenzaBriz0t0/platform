FROM python:3.13-slim-bookworm

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential ca-certificates curl gfortran libx11-dev libxext-dev xauth xvfb \
    && rm -rf /var/lib/apt/lists/*

ENV AVL_BIN=/opt/avl-cache/3.52/bin/avl \
    AVL_SAMPLE_DIR=/opt/avl-cache/3.52/runs \
    PATH="/opt/avl-cache/3.52/bin:${PATH}"

WORKDIR /workspace
COPY pyproject.toml ./
COPY src ./src
RUN pip install --no-cache-dir -e .

COPY docker/start-avl.sh /usr/local/bin/start-avl
ENTRYPOINT ["sh", "/usr/local/bin/start-avl"]
CMD ["sleep", "infinity"]
