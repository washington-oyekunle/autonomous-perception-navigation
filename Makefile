.PHONY: install test lint format demo

install:
	python -m pip install -e ".[dev,visualization]"

test:
	pytest

lint:
	ruff check src tests

format:
	ruff format src tests

demo:
	apn-demo --plot
