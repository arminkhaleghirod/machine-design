// The guided tour. Each step says what to show, how to open it up, where to look from, and what to point at.
// show: sections drawn (null for everything). cut: [axis, position mm, side kept]. look: [azimuth, elevation, padding].
// drop: hide parts by name. frame: {box:[x0,x1,y0,y1,z0,z1]} in mm. labels: [section, part name, caption, which copy].
const ENGINE = ['engine_cold', 'engine_hot', 'engine_ext'];
export const STEPS = [
  { id:'plant', nav:'The whole plant', title:'One jet engine, one power plant', show:null, covers:true, look:[-34, 17, 1.0], run:false,
    text:`<p>Air goes in through the filter house on the upper left. Exhaust leaves through the stack on the right. In between, one long line of shafts turns the engine's power into electricity.</p><p>Scroll to follow the power from the air intake to the grid. You can drag the model at any point.</p>`,
    labels:[['inlet', /^Weather hood/, 'Air filter house', 6], ['exhaust', /^Stack casing, front/, 'Exhaust stack'], ['enclosure', /^Removable roof section: casing/, 'Generator and gearbox room'], ['modules', /coalescing filter F-101: shell/i, 'Fuel gas module']] },

  { id:'intake', nav:'Air intake', title:'Air: 56 kilograms every second', show:['inlet'], covers:false, look:[-42, 20, 1.0],
    text:`<p>Turbine blades hate dust, so the air first passes 64 filter elements. Sound-absorbing baffles stop the compressor's whine from escaping, then curved vanes turn the flow down into a chamber around the drive shaft.</p>`,
    figures:[['46 m³', 'of air a second at 15 °C'], ['64', 'final filters']],
    labels:[['inlet', /^Final filter/, 'Filters', 20], ['inlet', /baffle, face sheet/, 'Silencer baffles', 8], ['inlet', /^Turning vane/, 'Turning vanes', 4], ['inlet', /tunnel/i, 'Tunnel for the drive shaft']] },

  { id:'engine', nav:'The engine', title:'The engine, minus its fan', show:ENGINE, covers:true, look:[-38, 16, 1.02],
    text:`<p>This is the core of a CFM56-7B, the engine on the Boeing 737. The big front fan that pushes the airplane is gone, because here the engine only has to turn a shaft.</p><p>The size, stage counts and speeds match its public certificate. The insides are my own design, because the manufacturer's drawings are not public.</p>`,
    figures:[['5,011 rpm', 'low-pressure shaft'], ['14,200 rpm', 'high-pressure shaft']],
    labels:[['engine_cold', /^Inlet bellmouth$/, 'Inlet'], ['engine_cold', /^Front frame outer ring/, 'Front frame'], ['engine_hot', /^Fuel nozzle body/, 'Fuel nozzles', 4], ['engine_hot', /^LP turbine case/, 'Turbine case']] },

  { id:'compress', nav:'Compressors', title:'Fourteen stages squeeze the air', show:ENGINE, covers:true, cut:['y', 0, 'high'], look:[0, 3, 1.0], frame:{box:[2050, 3880, -300, 760, 1330, 2570]},
    text:`<p>Five low-pressure stages, then nine high-pressure stages, bring the air to about 29 times atmospheric pressure.</p><p>The first two stages are new. The fan used to give the core a head start on pressure. Take it away and the engine would lose more than a third of its air, so these two stages put that pressure back. GE did much the same when it turned its CF6 engine into the LM6000.</p>`,
    figures:[['29 : 1', 'pressure ratio'], ['541 °C', 'just from squeezing it']],
    labels:[['engine_cold', /^LP stage 1 blisk/, 'New stages 1 and 2', [2590, 0, 2375]], ['engine_cold', /^Booster drum/, 'Original boosters', [2850, 0, 2370]], ['engine_cold', /^HP drum/, 'Nine high-pressure stages', [3640, 0, 2212]], ['engine_cold', /^LP front stub shaft/, 'Drive shaft, out the front', [2420, 0, 1860]]] },

  { id:'burn', nav:'Combustor and turbines', title:'Fire, then five turbine stages', show:ENGINE, covers:true, cut:['y', 0, 'high'], look:[0, 3, 1.0], frame:{box:[3800, 4860, -300, 660, 1290, 2610]},
    text:`<p>Natural gas burns at 20 nozzles. An equal weight of water is sprayed in with it, which cools the flame and holds down nitrogen oxides.</p><p>One high-pressure turbine drives the compressor. Four low-pressure stages take what is left, and that is the power we keep.</p>`,
    figures:[['1,281 °C', 'into the turbine'], ['1.13 kg/s', 'of gas, continuous']],
    labels:[['engine_hot', /^Fuel nozzle body/, 'Fuel and water nozzle', 0], ['engine_hot', /^HP turbine disc/, 'High-pressure turbine', [4280, 0, 2302]], ['engine_hot', /^LP stage 4 blade/, 'Four low-pressure stages', [4500, 0, 2410]], ['engine_hot', /^LP turbine shaft/, 'Shaft to the gearbox', [4050, 0, 1900]]] },

  { id:'piston', nav:'The missing fan', title:'What the missing fan was hiding', show:ENGINE, covers:true, cut:['y', 0, 'high'], look:[14, 6, 1.0], frame:{box:[4480, 4880, -260, 420, 1560, 2340]},
    text:`<p>In flight, the fan pulls its shaft forward and the turbine pushes it back, and the two nearly cancel. Remove the fan and about 110 kN, the weight of 11 tonnes, pushes the shaft backward.</p><p>That would wear out its thrust bearing in roughly 130 hours. So I added this disc with pressurized air behind it, which pushes back.</p>`,
    figures:[['130 h', 'bearing life without it'], ['54,000 h', 'with it']],
    labels:[['engine_hot', /^Balance piston$/, 'Balance piston', [4665, 0, 2150]], ['engine_hot', /^No\. 5 bearing support/, 'Rear bearing', [4740, 0, 1855]]] },

  { id:'accessories', nav:'Mounts and pipes', title:'Everything hanging off the engine', show:ENGINE, covers:true, look:[-142, 14, 1.02],
    text:`<p>A small gearbox underneath, driven by a shaft from the engine's core, runs its oil pumps. A hydraulic motor on the same gearbox spins the engine up to start it.</p><p>Two large ducts carry away the air the front compressor has to dump when the generator is spinning without a load. The engine hangs from pivots at the front, so its hot end is free to grow backward.</p>`,
    figures:[['20', 'fuel and water nozzles to feed'], ['20 kg/s', 'of air the ducts can dump']],
    labels:[['engine_ext', /^Accessory gearbox housing, front/, 'Accessory gearbox'], ['engine_ext', /bleed duct/i, 'Bleed air duct'], ['engine_ext', /^Front engine tower, right/, 'Front mount']] },

  { id:'coupling', nav:'Drive shafts', title:'Why there is no shear pin', show:['couplings', 'gearbox'], covers:false, look:[-30, 20, 1.0], frame:{box:[-1450, 2350, -260, 1100, 1500, 2400]},
    text:`<p>Drive lines often have a pin that snaps to protect the machine. Here that would be the dangerous choice: with nothing left to push against, the turbine would pass its certified speed limit in about a tenth of a second.</p><p>So the shafts are sized to survive the worst electrical short circuit instead. Thin steel discs in the couplings flex to take up heat growth and small misalignments.</p>`,
    figures:[['0.12 s', 'to overspeed if a shaft let go'], ['1.9 ×', 'normal torque in a short circuit']],
    labels:[['couplings', /^High speed spacer/, 'High-speed shaft, from the engine'], ['couplings', /^Low speed spacer/, 'Low-speed shaft, to the generator'], ['couplings', /^High speed disc pack, gearbox end/, 'Flexing discs']] },

  { id:'gearbox', nav:'Gearbox', title:'5,011 rpm in, 1,800 rpm out', show:['gearbox', 'couplings'], covers:false, look:[-28, 34, 1.0], frame:{box:[-1000, 1050, -430, 1340, 1150, 2560]}, run:true,
    text:`<p>The turbine works best near 5,000 rpm. A four-pole generator has to turn at exactly 1,800 to make 60-cycle power. This gearbox joins the two.</p><p>A 37-tooth pinion drives a 103-tooth wheel. Both numbers are prime, so every tooth meets every other tooth and wear evens out. The teeth slant both ways so their sideways forces cancel.</p>`,
    figures:[['25 MW', 'design rating'], ['97 m/s', 'tooth speed'], ['99.1 %', 'efficient']],
    labels:[['gearbox', /^Pinion with/, 'Pinion, 37 teeth'], ['gearbox', /^Wheel rim/, 'Wheel, 103 teeth'], ['gearbox', /^Oil pump body/, 'Oil pump'], ['gearbox', /^Barring motor: frame/, 'Barring motor']] },

  { id:'film', nav:'Bearings', title:'Four tonnes, floating on oil', show:['gearbox'], covers:false, cut:['x', 480, 'low'], look:[62, 12, 1.0], frame:{box:[330, 640, -250, 250, 1700, 2200]},
    text:`<p>Nothing metal touches while this runs. Each end of the pinion rides on five pads that tilt by themselves, on an oil film about 53 microns thick. That is thinner than a human hair, and it carries 14 tonnes.</p><p>I solved the oil pressure in each film directly. The solver came within 2 % of the textbook answer on a case with a known solution.</p>`,
    figures:[['53 µm', 'pinion oil film'], ['31 µm', 'wheel oil film']],
    labels:[['gearbox', /^Pinion bearing pad, upper/, 'Tilting pad', 0], ['gearbox', /^Pinion with/, 'Pinion shaft'], ['gearbox', /^Bearing cap/, 'Bearing cap', 0]] },

  { id:'generator', nav:'Generator', title:'Where it becomes electricity', show:['generator'], covers:false, look:[-48, 20, 1.0], run:true, frame:{box:[-6100, -1350, -420, 1820, 830, 3070]},
    drop:/^(Air|Bearing housing|Drain|Earthing|End shield|Exciter (air|end|frame|outlet|term)|Frame|Heater|Hood|Hot air|Inspection|Instrument|Lifting|Main terminal|Oil|Outer air|Space|Trunnion|Window|Foot|Sole|Hex|Stud|Washer|Shim|Weld neck|Gasket|Heavy hex)/,
    text:`<p>The rotor is an electromagnet weighing over 20 tonnes. As it turns, it drives current through 192 copper bars around it, joined at the ends into three phases, colored here red, yellow and blue.</p><p>My first design had a natural vibration at 1,746 rpm, right beside its running speed of 1,800. It would have shaken itself apart, so I redesigned the shaft.</p>`,
    figures:[['13,800 V', 'three phase'], ['98.3 %', 'efficient'], ['34 %', 'clear of vibration now']],
    labels:[['generator', /^Stator core packet/, 'Steel core', 12], ['generator', /^Rotor forging/, 'Rotor'], ['generator', /^Stator bar copper in the end arms, bottom/, 'Copper coils', 10], ['generator', /exciter/i, 'Exciter']] },

  { id:'base', nav:'Baseplate', title:'One base holds it all in line', show:['baseplate'], covers:true, look:[-36, 28, 1.0],
    text:`<p>The shafts have to stay lined up while the machine heats, twists and shakes, so everything bolts to one steel base. It ships as two halves that bolt together on site.</p><p>The main oil tank is built inside it, low enough for used oil to drain back by gravity.</p>`,
    figures:[['13.8 m', 'long'], ['32 t', 'of steel']],
    labels:[['baseplate', /^Splice plate, driven/, 'Joint between halves'], ['baseplate', /pedestal/i, 'Gearbox stand'], ['baseplate', /tank|manway/i, 'Built-in oil tank'], ['baseplate', /pad/i, 'Machined pads']] },

  { id:'oil', nav:'Oil system', title:'Oil has to flow even in a blackout', show:['lube', 'baseplate'], covers:true, look:[-32, 26, 1.0],
    text:`<p>Lose oil at full speed and the bearings are ruined in seconds. So there are three pumps: one driven by the gearbox itself, one electric spare, and one on batteries that keeps oil moving while the machine coasts to a stop.</p>`,
    figures:[['3', 'independent pumps'], ['630 L/min', 'to the gearbox alone']],
    labels:[['lube', /^Standby pump motor: motor frame/, 'Electric spare pump'], ['lube', /emergency|DC pump/i, 'Battery pump'], ['lube', /^Filter housing A/, 'Filters'], ['lube', /^Fan ring/, 'Oil cooler', 1]] },

  { id:'modules', nav:'Fuel, water, starting', title:'Fuel, water and a way to start', show:['modules'], covers:true, look:[-30, 20, 1.0],
    text:`<p>Two fast valves can cut the gas off in well under a tenth of a second, which is what stops the turbine running away if the grid drops out. Beside them sit the water injection pumps, the engine's own oil system, a hydraulic starter, and carbon dioxide bottles for fire.</p>`,
    labels:[['modules', /coalescing filter F-101: shell/i, 'Gas filter'], ['modules', /^Water pump motor: frame/, 'Water pumps', 0], ['modules', /^Start pump motor: frame/, 'Hydraulic starter'], ['modules', /^CO2 cylinder 45 kg: shell/, 'Fire bottles', 3]] },

  { id:'exhaust', nav:'Exhaust', title:'Out through the stack', show:['exhaust'], covers:false, look:[-38, 10, 1.0],
    text:`<p>The gas leaves the turbine at about 494 °C. A widening cone slows it down first, which recovers pressure and adds power. Then it turns upward, passes between sound baffles, and leaves 13 meters up.</p>`,
    figures:[['494 °C', 'exhaust gas'], ['58 kg/s', 'flow']],
    labels:[['exhaust', /diffuser.*(outer|cone)|outer cone/i, 'Diffuser'], ['exhaust', /baffle face sheet/i, 'Sound baffles', 6], ['exhaust', /^Damper blade/, 'Closing damper', 2]] },

  { id:'room', nav:'Enclosure', title:'A quiet, fire-safe room', show:['enclosure', 'baseplate'], covers:true, look:[-35, 18, 1.0],
    text:`<p>Insulated panels keep the noise in. Fans sweep the engine room so leaked gas cannot collect, and gas, flame and heat detectors can flood it with carbon dioxide. A whole wall section unbolts so the engine can roll out sideways.</p>`,
    labels:[['enclosure', /^Extract fan motor: motor frame/, 'Extract fans', 0], ['enclosure', /hoist beam/i, 'Engine hoist'], ['enclosure', /door leaf casing/i, 'Doors', 0]] },

  { id:'electrical', nav:'Electrical', title:'From 13,800 volts to the grid', show:['electrical'], covers:false, look:[150, 26, 1.0],
    text:`<p>Power leaves through a breaker that can interrupt a short circuit. The control house also holds the turbine controls, motor supplies, and a battery bank that keeps the emergency oil pump and controls alive when everything else is dark.</p>`,
    labels:[['electrical', /breaker/i, 'Generator breaker'], ['electrical', /^Battery cell/, 'Battery bank', 20], ['electrical', /^Transformer tank/, 'Transformer'], ['electrical', /^Motor control centre/, 'Motor control', 1]] },

  { id:'steel', nav:'Steel and concrete', title:'Holding it up, and holding it still', show:['structure'], covers:false, look:[-34, 16, 1.0],
    text:`<p>The foundation weighs several times more than the machinery, so vibration has something heavy to fight. Hide the concrete, as here, and you can see its reinforcing steel. Separate columns carry the filter house and stack, so their weight never bends the shaft line.</p>`,
    labels:[['structure', /^Reinforcing bar, lengthwise/, 'Reinforcing steel', 20], ['structure', /^Stair tread/, 'Stairs', 10], ['structure', /^Sampling platform/, 'Sampling platform', 2]] },

  { id:'running', nav:'Running', title:'All of it, running', show:['engine_cold', 'engine_hot', 'engine_ext', 'couplings', 'gearbox', 'generator', 'baseplate', 'inlet', 'exhaust'], covers:true, cut:['z', 1948, 'low'], look:[-16, 50, 1.0], frame:{box:[-6600, 7200, -1400, 2100, 900, 1950]}, run:true,
    text:`<p>Here is the whole shaft line, sliced open at shaft height and turning at the right relative speeds: engine, gearbox and generator.</p><p>You can take over from here. Everything can be cut, pulled apart, hidden or clicked.</p>`,
    explore:true }
];
