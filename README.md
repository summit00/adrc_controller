# ADRC Control Demos (Python)

This project demonstrates **Active Disturbance Rejection Control (ADRC)** applied to an RL (Resistor–Inductor) circuit and a DC motor, with simulation and visualization implemented in Python.

---

## Project Structure

- `demos/`  
  Example scripts for running ADRC controllers on the RL circuit and DC motor:
  - `adrc_dc_motor.py`: DC motor controlled by a second-order ADRC controller
  - `adrc_RL_circuit.py`: RL circuit controlled by a first-order ADRC controller
- `docs/`  
  Documentation and tutorials, including detailed ADRC theory and tuning guides.
- `adrc/`  
  ADRC controller implementation.
- `simulation/`  
  Framework for simulating and plotting the control system.
- `simulation/plants/`  
  Plant models (RL circuit, DC motor).
- `tests/`  
  Unit tests.

---

## How It Works

- **ADRC Controller:**  
  Robust controller with real-time disturbance estimation. First-order ADRC is used for the RL circuit, and second-order ADRC for the DC motor.

- **Simulation:**  
  All simulation logic, plant modeling, and visualization are handled in Python.

---

## Example Output

Below is a typical result from running a demo.  
The ADRC controller regulates the plant output to track the setpoint:

![Example Output](docs/image.png)

- **Top:** Plant output (orange) tracks the setpoint (blue dashed).
- **Bottom:** Control input applied by the controller.

---

## Getting Started

1. *(Optional)* Create and activate a virtual environment:

   ```bash
   python -m venv venv
   # Windows:
   venv\Scripts\activate
   # macOS / Linux:
   source venv/bin/activate
   ```

2. Install dependencies:

   ```bash
   pip install -r requirements.txt
   ```

3. Run a demo script:

   ```bash
   python demos/adrc_RL_circuit.py
   python demos/adrc_dc_motor.py
   ```

---

## Demo Scripts

- **RL Circuit with ADRC** (`demos/adrc_RL_circuit.py`)
  - Uses a first-order ADRC controller to regulate current in an RL circuit.
  - Tuning parameters: sample time, observer bandwidth, controller bandwidth, `b0`.

- **DC Motor with ADRC** (`demos/adrc_dc_motor.py`)
  - Uses a second-order ADRC controller to regulate speed of a DC motor.
  - Tuning parameters: sample time, observer bandwidth, controller bandwidth, `b0`.

---

## Learn More

- Read the [ADRC Tutorial](docs/ADRC_TUTORIAL.md) for an explanation of how ADRC works and how to tune it.
- See the code comments and [Wikipedia: Active Disturbance Rejection Control](https://en.wikipedia.org/wiki/Active_disturbance_rejection_control) for additional theory and references.

---

## License

This project is licensed under the [MIT License](LICENSE).

