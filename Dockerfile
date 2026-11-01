FROM python:3.12-slim

RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY pyproject.toml README.md LICENSE ./
COPY engine engine
COPY backend backend
COPY research research
COPY scenarios scenarios
COPY tests tests

RUN pip install --no-cache-dir -e ".[dev]"

ENV AEROSIM_DATA_DIR=/app/data
EXPOSE 8000
CMD ["uvicorn", "backend.app:app", "--host", "0.0.0.0", "--port", "8000"]
