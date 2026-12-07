.PHONY: help build up down shell clean rebuild demo test

# Run from this directory: cd docker && make <target>
help:
	@echo "Available targets:"
	@echo "  build    - Build the Docker image"
	@echo "  up       - Start the container in the background"
	@echo "  shell    - Open a shell in the running container"
	@echo "  down     - Stop the container"
	@echo "  clean    - Remove containers, volumes and the image"
	@echo "  rebuild  - Clean, then build from scratch"
	@echo "  demo     - Run demos 07_plan_and_time and 05_compare_planners in a fresh container"
	@echo "  test     - Run the full test suite (including OMPL) in a fresh container"

build:
	docker compose build

up:
	docker compose up -d

down:
	docker compose down

shell:
	docker compose exec arm-planning bash

clean:
	docker compose down -v
	docker rmi arm-planning-is-not-magic:latest 2>/dev/null || true

rebuild: clean build

# `run --rm` starts a throwaway container, so these work right after `make build` (no `make up` needed).
demo:
	docker compose run --rm arm-planning python3 demos/07_plan_and_time.py
	docker compose run --rm arm-planning python3 demos/05_compare_planners.py --parameterizer toppra

test:
	docker compose run --rm arm-planning pytest tests/
