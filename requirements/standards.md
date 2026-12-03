# Standards learning register

This is a reading and applicability register for a prototype verification portfolio. It is not a normative interpretation, compliance checklist, certification plan, or claim that the listed standards apply to a particular product. Verify edition, scope, national adoption, and access to the full text before using a standard to make a design or compliance decision.

| Reference | Why it is worth studying here | Project evidence to build | Boundary |
|---|---|---|---|
| IEC 61508 series, *Functional safety of electrical/electronic/programmable electronic safety-related systems* | General functional-safety lifecycle concepts: hazard/risk analysis, safety requirements, verification, validation, and change/configuration evidence. | Trace hazards to safety requirements and tests; record assumptions, independence limits, and unresolved risks. | Do not assign a SIL or claim compliance from this learning project. Whether IEC 61508 is the governing standard depends on the product/use context. |
| IEC 61800-5-2, *Adjustable speed electrical power drive systems - Safety requirements - Functional* | Functional-safety concepts specifically for power drive systems are relevant to motor-control and drive safety discussions. | Relate drive-level safe-state and fault-response requirements to the motor-control architecture, then identify what evidence is missing. | Applicability and required safety functions must be confirmed for the intended product. A software gate-disable test alone is not drive-system certification evidence. |
| IEC 61800-5-1, *Adjustable speed electrical power drive systems - Safety requirements - Electrical, thermal and energy* | Useful lens for the electrical/thermal/energy risks around an inverter, DC link, and motor drive. | Record component ratings, energy isolation/discharge, and bench safeguards as hardware evidence. | This repository does not yet inspect or validate the power stage against the standard. |
| IEC 60204-1, *Safety of machinery - Electrical equipment of machines - General requirements* | May help structure electrical-equipment and stop/isolation questions for a laboratory setup. | Document the bench supply, disconnect, wiring, and test setup where relevant. | This is not automatically the governing standard for an ESC, drone, or laboratory experiment; determine scope first. |

Official catalogue entry points:

- [IEC Webstore search: IEC 61508](https://webstore.iec.ch/en/search?query=IEC%2061508)
- [IEC Webstore search: IEC 61800-5-2](https://webstore.iec.ch/en/search?query=IEC%2061800-5-2)
- [IEC Webstore search: IEC 61800-5-1](https://webstore.iec.ch/en/search?query=IEC%2061800-5-1)
- [IEC Webstore search: IEC 60204-1](https://webstore.iec.ch/en/search?query=IEC%2060204-1)

The device under test is a commercial actuator with closed firmware, so lifecycle and design evidence for its internals is not available here; this project can only provide black-box, bench-level test evidence.

For drone use, this IEC list is not a substitute for determining aviation/UAS rules, product category, operating jurisdiction, or other applicable standards. Those decisions are outside the current bench-prototype scope.
