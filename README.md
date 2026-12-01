# prince
The Prince lightweight block cipher in Verilog.

### Actions
[![Icarus Verilog](https://github.com/secworks/prince/actions/workflows/icarus.yml/badge.svg?branch=master&event=push)](https://github.com/secworks/prince/actions/workflows/icarus.yml)
[![Verilator lint](https://github.com/secworks/prince/actions/workflows/verilator.yml/badge.svg?branch=master&event=push)](https://github.com/secworks/prince/actions/workflows/verilator.yml)
[![Lattice iCE40](https://github.com/secworks/prince/actions/workflows/ice40.yml/badge.svg?branch=master&event=push)](https://github.com/secworks/prince/actions/workflows/ice40.yml)
[![Lattice ECP5](https://github.com/secworks/prince/actions/workflows/ecp5.yml/badge.svg?branch=master&event=push)](https://github.com/secworks/prince/actions/workflows/ecp5.yml)
[![Gowin](https://github.com/secworks/prince/actions/workflows/gowin.yml/badge.svg?branch=master&event=push)](https://github.com/secworks/prince/actions/workflows/gowin.yml)
[![AMD Artix-7](https://github.com/secworks/prince/actions/workflows/artix7.yml/badge.svg?branch=master&event=push)](https://github.com/secworks/prince/actions/workflows/artix7.yml)
[![LibreLane SKY130](https://github.com/secworks/prince/actions/workflows/sky130.yml/badge.svg?branch=master&event=workflow_dispatch)](https://github.com/secworks/prince/actions/workflows/sky130.yml)
[![LibreLane GF180MCU](https://github.com/secworks/prince/actions/workflows/gf180mcu.yml/badge.svg?branch=master&event=workflow_dispatch)](https://github.com/secworks/prince/actions/workflows/gf180mcu.yml)
[![actionlint](https://github.com/secworks/prince/actions/workflows/actionlint.yml/badge.svg?branch=master&event=push)](https://github.com/secworks/prince/actions/workflows/actionlint.yml)

[![FuseSoC](https://img.shields.io/badge/Powered%20by-FuseSoC-blue)](https://github.com/olofk/fusesoc)
[![Edalize](https://img.shields.io/badge/Powered%20by-Edalize-blue)](https://github.com/olofk/edalize)

## Status
Core is functionally completed. Both core and top level provides correct
results for all test vectors. The core is lint clean. The core has been
implemented in hardware.


## Introduction
[Prince](https://eprint.iacr.org/2012/529.pdf) is a lightweight, low
latency block cipher suitable for Iot and embedded systems. The key is
128 bits and the block size is 64 bits.

### Contact information ##

Assured provides customer support including customization, integration
and system development related to the core. For more informantion,
please contact [Assured Security
Consultants](https://www.assured.se/contact).


## Implementation details
The implementation is currently a pipelined designs with three pipeline
stages. With a cycle to initalize the state and a cycle for latching the
result the latency is five cycles. The design does not use any RAM
blocks nor DSPs.


## FuseSoC
This core is supported by the
[FuseSoC](https://github.com/olofk/fusesoc) core package manager and
build system. Some quick  FuseSoC instructions:

Install FuseSoC
~~~
pip install fusesoc
~~~

Create and enter a new workspace
~~~
mkdir workspace && cd workspace
~~~

Register prince as a library in the workspace
~~~
fusesoc library add prince /path/to/prince
~~~
...if repo is available locally or...
...to get the upstream repo
~~~
fusesoc library add prince https://github.com/secworks/prince
~~~

Run tb_prince testbench
~~~
fusesoc run --target=tb_prince secworks:crypto:prince
~~~

Run with modelsim instead of default tool (icarus)
~~~
fusesoc run --target=tb_prince --tool=modelsim secworks:crypto:prince
~~~


## Implementation results

### Altera Cyclone V
* Device: 5CGXFC7C7F23C8
* Tool version: Intel Quartus Prime 19.1
* ALMs: 993
* Regs: 716
* Fmax: 102 MHz

### Xilinx Artix-7
* Device: xc7a200tsbv484-2
* Tool version: Vivado 2019.2
* LUTs: 1587
* FFs: 646
* Fmax: 150 MHz
