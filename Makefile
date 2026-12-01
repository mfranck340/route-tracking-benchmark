.PHONY: build build-clean run smoke validate validate-full demo tables media
IMAGE_NAME ?= control-ddmpc
PYTHON ?= python3
CARLA_HOST ?= localhost
CARLA_PORT ?= 2000
RUN_NAME ?= validation
VALIDATION_ARGS ?=
build:
	docker build -t $(IMAGE_NAME) .
build-clean:
	docker build --pull --no-cache -t $(IMAGE_NAME) .
run:
	docker run --rm -it --user "$(shell id -u):$(shell id -g)" --network host -v "$(CURDIR):/workspace" $(IMAGE_NAME)
smoke:
	docker run --rm $(IMAGE_NAME) python3 scripts/smoke_test.py
validate:
	mkdir -p "$(CURDIR)/logs"
	docker run --rm --user "$(shell id -u):$(shell id -g)" --network host -v "$(CURDIR)/logs:/results" $(IMAGE_NAME) python3 /workspace/scripts/validate_workflow.py --host "$(CARLA_HOST)" --port "$(CARLA_PORT)" --output-dir "/results/$(RUN_NAME)" $(VALIDATION_ARGS)
validate-full: VALIDATION_ARGS = --full-routes
validate-full: validate
demo:
	$(PYTHON) -m code_control.carla_scripts.main --controller LQR --route 16
tables:
	$(PYTHON) -m code_control.carla_scripts.visualize.table_scenario
	$(PYTHON) -m code_control.carla_scripts.visualize.table_velocity
media:
	$(PYTHON) scripts/render_readme_media.py
