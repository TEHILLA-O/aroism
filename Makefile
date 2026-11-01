.PHONY: install test backend frontend

install:
	python -m pip install -e ".[dev]"
	cd frontend && npm install

test:
	pytest

backend:
	python -m uvicorn backend.app:app --host 127.0.0.1 --port 8000

frontend:
	cd frontend && npm run dev

hover:
	python -m engine.cli run scenarios/hover.yaml --output data/reports/hover
