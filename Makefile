# Короткі команди. Усе інше — у README.md (Quick start) і scripts/RUNBOOK.md.
PYTHON ?= python3.12
VENV   := .venv
BIN    := $(VENV)/bin

.PHONY: setup test analysis

setup: ## venv + залежності аналізу й розробки + pre-commit
	$(PYTHON) -m venv $(VENV)
	$(BIN)/pip install --upgrade pip
	$(BIN)/pip install -r requirements.txt -r requirements-dev.txt
	$(BIN)/pre-commit install

test: ## юніт-тести конвеєра (черга, eval, ORB-SLAM3 обгортки, статус)
	$(BIN)/pytest -q scripts

analysis: ## перерахувати таблиці й графіки results/analysis/ з траєкторій у data/team_2026-11-20/
	$(BIN)/python scripts/analysis/aggregate.py
	$(BIN)/python scripts/analysis/common_window.py
	$(BIN)/python scripts/analysis/figures.py
