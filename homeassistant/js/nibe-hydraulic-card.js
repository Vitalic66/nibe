
class NibeHydraulicCard extends HTMLElement {

  constructor() {
    super();

    this.attachShadow({ mode: "open" });

    this._initialized = false;
    this._loading = false;
    this._hass = null;
    this._svg = null;
	
	
    this._sensorElements = [];

    // Entity, X %, Y %, Nachkommastellen

    this._sensors = [

      // ACVM 270 Inneneinheit

      ["sensor.nibe_acvm_270_split_pumpengeschwindigkeit", 50.5, 44, 0],
      ["sensor.nibe_acvm_270_split_brauchwasser_oben", 57, 57, 1],
      ["sensor.acvm_270_kesseldruck", 48, 57, 2],
      ["sensor.nibe_acvm_270_split_brauchwasser_unten", 53, 85, 1],
      ["sensor.acvm_270_bw_temperatur", 32, 5, 1],
      ["sensor.nibe_acvm_270_split_kondensator_aus_max", 52, 39.5, 1],

      // AMS 10/8 Außeneinheit

      ["sensor.nibe_acvm_270_split_verd_temp_tho_r1", 5, 70, 1],
      ["sensor.nibe_acvm_270_split_verd_temp_tho_r2", 5, 87, 1],
      ["sensor.nibe_acvm_270_split_heissgastemp_tho_d", 22, 70, 1],
      ["sensor.nibe_acvm_270_split_hochdruck", 22, 78, 1],
      ["sensor.nibe_acvm_270_split_niederdruck", 22, 82, 1],
      ["sensor.nibe_acvm_270_split_gradminuten", 22, 86, 0],
      ["sensor.nibe_acvm_270_split_sauggastemp_tho_s", 12.5, 70, 1],
      ["sensor.nibe_acvm_270_split_invertertemp_tho_ip", 33, 45, 1],
      ["sensor.nibe_acvm_270_split_atemp_am_ams_tho_a", 5, 66, 1],

      // Heizkreis

      ["sensor.nibe_acvm_270_split_vorlauf_ist", 51, 25, 1],
      ["sensor.nibe_acvm_270_split_rucklauf", 63, 25, 1],

      // Haus und Außentemperatur

      ["sensor.nibe_acvm_270_split_aussentemperatur", 5, 52, 1],
      ["sensor.gw3000a_outdoor_temperature", 12, 46, 1],
      ["sensor.gw3000a_indoor_temperature", 21.5, 52, 1],

      // Pufferspeicher

      ["sensor.acvm_270_ofentank_temperatur", 84.5, 57, 1],

      // Wasserführender Kamin

      ["sensor.wohnzimmer_kamin_monitor_ofenrohr_temperatur", 84, 2, 1],
      ["sensor.wohnzimmer_kamin_monitor_rucklauf_temperatur", 79, 35, 1],
      ["sensor.wohnzimmer_kamin_monitor_vorlauf_temperatur", 93, 35, 1]

    ];
		
    this._iconElements = [];

    this._icons = [

      // Heizstäbe L1, L2, L3

      {
        entity: "switch.heizstab_pufferspeicher_switch_0",
        icon: "mdi:flash-outline",
        x: 85,
        y: 70,
        onColor: "red",
        offColor: "grey",
        toggle: true
      },

      {
        entity: "switch.heizstab_pufferspeicher_switch_1",
        icon: "mdi:flash-outline",
        x: 85,
        y: 76,
        onColor: "red",
        offColor: "grey",
        toggle: true
      },

      {
        entity: "switch.heizstab_pufferspeicher_switch_2",
        icon: "mdi:flash-outline",
        x: 85,
        y: 82.5,
        onColor: "red",
        offColor: "grey",
        toggle: true
      },

      // Heizstabautomatik

      {
        entity: "input_boolean.heizstab_auto_deaktiveren",
        icon: "mdi:water-boiler-auto",
        x: 85.5,
        y: 62.5,
        onColor: "green",
        offColor: "red",
        toggle: true
      },

      // Kamin-Umwälzpumpe

      {
        entity: "binary_sensor.garage_ofen_umwalzpumpe_status",
        icon: "mdi:pump",
        x: 95,
        y: 7,
        onColor: "green",
        offColor: "red",
        toggle: false
      },

      // Pufferspeicher-Umwälzpumpe

      {
        entity: "switch.puffer_umwalzpumpe",
        icon: "mdi:pump",
        x: 69.5,
        y: 62.5,
        onColor: "green",
        offColor: "red",
        toggle: true
      },

      // Interne Nibe-Heizstufen

      {
        entity: "sensor.acvm_270_display_zeile_1_stufe_1",
        icon: "mdi:roman-numeral-1",
        x: 43.5,
        y: 87,
        onColor: "red",
        hideWhenOff: true
      },

      {
        entity: "sensor.acvm_270_display_zeile_1_stufe_2",
        icon: "mdi:roman-numeral-2",
        x: 45.5,
        y: 87,
        onColor: "red",
        hideWhenOff: true
      },

      {
        entity: "sensor.acvm_270_display_zeile_1_stufe_3",
        icon: "mdi:roman-numeral-3",
        x: 48.5,
        y: 87,
        onColor: "red",
        hideWhenOff: true
      }

    ];
	
	this._flowElements = [];

    this._flows = [

      // Nibe - Heizkörper Vorlauf

      { index: 14, circuit: "heating", reverse: true, color: "#ffaaaa" },
      { index: 68, circuit: "heating", reverse: true, color: "#ffaaaa" },
      { index: 59, circuit: "heating", reverse: true, color: "#ffaaaa" },

      // Nibe - Heizkörper Rücklauf

      { index: 64, circuit: "heating", reverse: false, color: "#aaddff" },
      { index: 12, circuit: "heating", reverse: true, color: "#aaddff" },
      { index: 10, circuit: "heating", reverse: false, color: "#aaddff" },
	  
	  // Heizschlange - Vorlauf
      {
        index: 55,
        circuit: "heating",
        reverse: false,
        color: "#ffaaaa",
        d: "M 350.01 130.75 V 45.75 Q 350.01 35.75 355.01 40.75 Q 360.01 40.75 360.01 45.75 V 125.75 Q 360.01 130.75 365.01 130.75 Q 370.01 130.75 370.01 125.75 V 45.75 Q 370.01 40.75 375.01 40.75 Q 380.01 40.75 380.01 45.75 V 125.75 Q 380.01 130.75 385.01 130.75 Q 390.01 130.75 390.01 125.75 V 45.75 Q 390.01 40.75 395.01 40.75 Q 400.01 40.75 400.01 45.75 V 125.75"
      },

      // Heizschlange - Rücklauf
      {
        index: 54,
        circuit: "heating",
        reverse: false,
        color: "#aaddff",
        d: "M 400.01 125.75 Q 400.01 130.75 405.01 130.75 Q 410.01 130.75 410.01 125.75 V 45.75 Q 410.01 40.75 415.01 40.75 Q 420.01 40.75 420.01 45.75 V 125.75 Q 420.01 130.75 425.01 130.75 Q 430.01 130.75 430.01 125.75 V 45.75 Q 430.01 40.75 435.01 40.75 Q 440.01 40.75 440.01 45.75 V 125.75"
      },

      // Pufferspeicher - Nibe

      { index: 2, circuit: "buffer", reverse: true, color: "#ffaaaa" },
      { index: 1, circuit: "buffer", reverse: false, color: "#aaddff" },

	  // Kamin - Pufferspeicher

	  // Vorlauf: Kamin -> Puffer
	  {
	    index: 61,
	    circuit: "fireplace",
	    reverse: true,
	    color: "#ffaaaa"
	  },

	  // Rücklauf: Puffer -> Kamin
	  {
	    index: 0,
	    circuit: "fireplace",
	    reverse: false,
	    color: "#aaddff",
	    d: "M 678 532.5 L 678 65.5 L 725 65.5"
	  },

	  // Rücklauf: waagerechtes Stück am Puffer
	  {
	    index: 16,
	    circuit: "fireplace",
	    reverse: false,
	    color: "#aaddff"
	  },
	  

      // Kältemittelkreislauf - Heißgas

      //{ index: 28, circuit: "refrigerant",
        //reverse: false, color: "#347a00" },
		
	  {
	    index: 28,
	    circuit: "refrigerant",
	    reverse: false,
	    color: "#347a00",
	    d: "M 75 472.51 L 118 472 L 138 472"
	  },

      { index: 34, circuit: "refrigerant",
        reverse: false, color: "#347a00" },


      { index: 4, circuit: "refrigerant",
        reverse: false, color: "#347a00",
        d: "M 215 472 L 215 275 L 335 275" },

      // Kältemittelkreislauf - Rückführung

      { index: 3, circuit: "refrigerant",
        reverse: false, color: "#347a00",
        d: "M 335 315 L 235 315 L 235 495" },

      { index: 29, circuit: "refrigerant",
        reverse: false, color: "#347a00",
        d: "M 235 495.51 L 115 495.51 L 115 567.01" },

      { index: 35, circuit: "refrigerant",
        reverse: true, color: "#347a00" },
		
	   // Kältemittelkreislauf - Verdampferschlange

      { index: 25,
        circuit: "refrigerant",
        reverse: false,
        color: "#347a00",
        d: "M 54.5 567.5 Q 50 567.5 50 562.51 L 50 477.51 Q 50 472.51 55 472.51 Q 60 472.51 60 477.51 L 60 557.5 Q 60 562.49 65 562.49 Q 70 562.49 70 557.5 L 70 477.6 Q 70 472.51 75 472.51"
      }


    ];


  }

  setConfig(config) {

    this.config = config;
	
	this._debug = config.debug === true;

    this.svgUrl = config.svg ||
      "/local/nibe/nibe-hydraulic.svg?v=2";

    if (!this._initialized && !this._loading) {
      this._build();
    }
  }

  async _build() {

    this._loading = true;

    this.shadowRoot.innerHTML = `
      <style>

        :host {
          display: block;
        }

        ha-card {
          padding: 0;
          overflow: hidden;
          background: var(--ha-card-background,
                          var(--card-background-color));
        }

		#hydraulic-container {
		  width: 100%;
		  position: relative;
		  container-type: inline-size;
		}

        #hydraulic-container > svg {
          display: block;
          width: 100%;
          height: auto;
          user-select: none;
        }

        .loading {
          padding: 20px;
          text-align: center;
          color: var(--secondary-text-color);
        }

        .error {
          padding: 20px;
          color: var(--error-color);
        }
		
		.sensor-value {
		  font-family: Arial, sans-serif;
		  font-size: 14px;
		  font-weight: 400;
		  fill: var(--primary-text-color, #ffffff);
		  text-anchor: middle;
		  dominant-baseline: central;
		  cursor: pointer;
		  user-select: none;
		}

		.sensor-value:hover {
		  fill: #ffb74d;
		}

		.sensor-value.unavailable {
		  opacity: 0.4;
		}
				

        #nibe-icon-layer {
          position: absolute;
          inset: 0;
          pointer-events: none;
          z-index: 1;
        }

        .hydraulic-icon {
          position: absolute;
          display: flex;
          align-items: center;
          justify-content: center;
          transform: translate(-50%, -50%);
          user-select: none;
          pointer-events: auto;
          transition: color 0.2s ease;
        }

        .hydraulic-icon ha-icon {
          display: block;
          flex-shrink: 0;
          --mdc-icon-size: var(--icon-size);
          pointer-events: none;
        }

        .hydraulic-icon.clickable {
          cursor: pointer;
        }

        .hydraulic-icon.clickable:hover {
          filter: brightness(1.4);
        }

        .hydraulic-icon.clickable:active {
          transform: translate(-50%, -50%) scale(0.85);
        }

        .hydraulic-icon.unavailable {
          opacity: 0.35;
          cursor: default;
        }

		

		.nibe-flow {
		  fill: none;
		  stroke-width: 2.5px;
		  stroke-dasharray: 6 12;
		  stroke-linecap: round;
		  pointer-events: none;
		  visibility: hidden;
		  animation: nibe-flow var(--flow-duration, 1.5s) linear infinite;
		  animation-play-state: paused;
		}

		.nibe-flow.reverse {
		  animation-direction: reverse;
		}

		.nibe-flow.active {
		  visibility: visible;
		  animation-play-state: running;
		}

		@keyframes nibe-flow {
		  from {
			stroke-dashoffset: 0;
		  }
		  to {
			stroke-dashoffset: -18;
		  }
		}




      </style>

      <ha-card>
        <div id="hydraulic-container">
          <div class="loading">
            Hydraulikschema wird geladen ...
          </div>
        </div>
      </ha-card>
    `;

    const container = this.shadowRoot
      .getElementById("hydraulic-container");

    try {

      // SVG-Datei laden

      const response = await fetch(this.svgUrl);

      if (!response.ok) {
        throw new Error(
          "HTTP " + response.status
        );
      }

      const svgText = await response.text();

      // SVG als XML verarbeiten

      const parser = new DOMParser();

      const svgDocument = parser.parseFromString(
        svgText,
        "image/svg+xml"
      );

      if (svgDocument.querySelector("parsererror")) {
        throw new Error("Ungültige SVG-Datei");
      }

      const svgElement = svgDocument.documentElement;

      if (svgElement.localName !== "svg") {
        throw new Error("Keine SVG-Grafik gefunden");
      }

      // SVG in die Karte übernehmen

      this._svg = document.importNode(
        svgElement,
        true
      );

      // Automatische Skalierung vorbereiten

      const width = parseFloat(
        this._svg.getAttribute("width")
      );

      const height = parseFloat(
        this._svg.getAttribute("height")
      );

      if (!this._svg.hasAttribute("viewBox")) {

        if (width > 0 && height > 0) {

          this._svg.setAttribute(
            "viewBox",
            `0 0 ${width} ${height}`
          );

        } else {
          throw new Error("SVG-Abmessungen fehlen");
        }

      }

      this._svg.removeAttribute("width");
      this._svg.removeAttribute("height");

      this._svg.setAttribute(
        "preserveAspectRatio",
        "xMidYMid meet"
      );

      this._svg.style.width = "100%";
      this._svg.style.height = "auto";

      container.replaceChildren(this._svg);
	  
	  // Ursprüngliche SVG-Pfadindizes speichern

	  this._svg.querySelectorAll("path").forEach((path, index) => {
	    path.setAttribute("data-original-index", index);
	  });
	  
	  this._buildFlows();
	  this._buildSensors();	  
	  this._buildIcons();
	  this._buildPumps();
	  this._buildFan();
	  this._buildFire();
	  
	  if (this._debug) {
		this._buildDebug();
	  }

      this._initialized = true;

      // SVG-Struktur für Entwicklung ausgeben

      console.info("NIBE HYDRAULIC: SVG loaded");

      console.table({
        paths: this._svg.querySelectorAll("path").length,
        groups: this._svg.querySelectorAll("g").length,
        rectangles: this._svg.querySelectorAll("rect").length,
        images: this._svg.querySelectorAll("image").length,
        texts: this._svg.querySelectorAll("text").length,
        ids: this._svg.querySelectorAll("[id]").length,
        viewBox: this._svg.getAttribute("viewBox")
      });

      this._update();

    } catch (error) {

      console.error(
        "NIBE HYDRAULIC: SVG load error",
        error
      );

      const message = document.createElement("div");

      message.className = "error";
      message.textContent =
        "Hydraulikschema konnte nicht geladen werden: "
        + error.message;

      container.replaceChildren(message);

    } finally {

      this._loading = false;

    }

  }
  
  
  
  _buildFlows() {

    //const paths = Array.from(
    //  this._svg.querySelectorAll("path")
    //);
	
	const paths = Array.from(
      this._svg.querySelectorAll("path:not(.nibe-flow)")
    );


    this._flowElements = [];

    for (const config of this._flows) {

      const original = paths[config.index];

      if (!original) {

        console.warn(
          "NIBE FLOW: Path not found",
          config.index
        );

        continue;

      }

      // Originalpfad kopieren

      const flow = original.cloneNode(false);
	  
	  // Optional korrigierte Pfadkoordinaten

      if (config.d) {
        flow.setAttribute("d", config.d);
      }

      flow.removeAttribute("id");
      flow.removeAttribute("data-path-index");
      flow.removeAttribute("style");

      flow.setAttribute("class", "nibe-flow");
      flow.setAttribute("fill", "none");
      flow.setAttribute("stroke", config.color);
      flow.setAttribute("pointer-events", "none");

      if (config.reverse) {
        flow.classList.add("reverse");
      }

      // Direkt neben dem Originalpfad einfügen.
      // Dadurch bleiben auch übergeordnete
      // SVG-Transformationen erhalten.

      original.after(flow);

      this._flowElements.push({
        config,
        element: flow
      });

    }

    console.info(
      "NIBE FLOW: " +
      this._flowElements.length +
      " paths initialized"
    );

  }
  
  _buildPumps() {

    const paths = Array.from(
      this._svg.querySelectorAll("path:not(.nibe-flow)")
    );

    const pumps = [
      {
        index: 13,
        x: 376.9,
        y: 314.9,
        offsetX: 1.9,
        offsetY: 0,
		scale: 1.2,
        direction: "ccw",
        duration: 1.2,
        entity: "sensor.acvm_270_display_zeile_1_pumpe",
        activeState: "1"
      },
      {
        index: 36,
        x: 512.9,
        y: 463.41,
        offsetX: 1.9,
        offsetY: 0,
		scale: 1.2,
        direction: "ccw",
        duration: 1.2,
        entity: "switch.puffer_umwalzpumpe",
        activeState: "on"
      },
      {
        index: 60,
        x: 722.9,
        y: 99.9,
        offsetX: 1.9,
        offsetY: 0,
		scale: 1.2,
        direction: "ccw",
        duration: 1.2,
        entity: "binary_sensor.garage_ofen_umwalzpumpe_status",
        activeState: "on"
      }
    ];


    this._pumpElements = [];

    const ns = "http://www.w3.org/2000/svg";

    for (const config of pumps) {

      const element = paths[config.index];

      if (!element) {
        console.warn("NIBE PUMP: Path not found", config.index);
        continue;
      }

      const x = config.x + (config.offsetX ?? 0);
      const y = config.y + (config.offsetY ?? 0);

      // Laufrad positionieren
      const housing = document.createElementNS(ns, "g");

	  housing.setAttribute(
	    "transform",
	    `translate(${x},${y}) scale(${config.scale ?? 1})`
	  );

      housing.style.display = "none";
      housing.style.pointerEvents = "none";

      // Rotierendes Laufrad
      const rotor = document.createElementNS(ns, "g");

      rotor.setAttribute("fill", "#000000");

      // Drei identische Schaufeln
      for (let i = 0; i < 3; i++) {

        const blade = document.createElementNS(ns, "path");

        blade.setAttribute(
          "d",
          "M 0 0 Q -3 -3 -1 -7 Q 4 -7 3 -2 Z"
        );

        blade.setAttribute(
          "transform", `rotate(${i * 120})`
        );

        rotor.appendChild(blade);

      }

      // Mittlere Nabe
      const hub = document.createElementNS(ns, "circle");

      hub.setAttribute("cx", "0");
      hub.setAttribute("cy", "0");
      hub.setAttribute("r", "1.8");

      rotor.appendChild(hub);

      // Rotation
      const animation = document.createElementNS(
        ns, "animateTransform"
      );

      const endAngle =
        config.direction === "ccw" ? -360 : 360;

      animation.setAttribute("attributeName", "transform");
      animation.setAttribute("type", "rotate");
      animation.setAttribute("from", "0 0 0");
      animation.setAttribute("to", `${endAngle} 0 0`);
      animation.setAttribute("dur", `${config.duration ?? 1.2}s`);
      animation.setAttribute("repeatCount", "indefinite");
      animation.setAttribute("begin", "indefinite");

      rotor.appendChild(animation);
      housing.appendChild(rotor);

      element.parentNode.insertBefore(
        housing, element.nextSibling
      );

      this._pumpElements.push({
        config,
        element,
        housing,
        rotor,
        animation,
        running: false
      });

    }

    console.info(
      "NIBE PUMP: " +
      this._pumpElements.length +
      " impellers initialized"
    );

  }

  

  _updatePumps() {

    if (!this._hass || !this._pumpElements) {
      return;
    }

    for (const pump of this._pumpElements) {

      const active =
        this._hass.states[pump.config.entity]?.state
        === pump.config.activeState;

      if (active === pump.running) {
        continue;
      }

      if (active) {

        // Originaldreieck ausblenden
        pump.element.style.visibility = "hidden";

        // Laufrad einblenden und starten
        pump.housing.style.display = "";
        pump.animation.beginElement();

      } else {

        // Laufrad stoppen und ausblenden
        pump.animation.endElement();
        pump.housing.style.display = "none";

        // Originaldreieck wieder anzeigen
        pump.element.style.visibility = "";

      }

      pump.running = active;

    }

  }
  
  
  _buildFan() {

    const ns = "http://www.w3.org/2000/svg";

    // Originale Lüfterschaufeln identifizieren

    const blade = Array.from(
      this._svg.querySelectorAll("path:not(.nibe-flow)")
    ).find(path =>
      path.getAttribute("d")?.startsWith(
        "M 9 524 L 59 516"
      ) &&
      path.getAttribute("transform") ===
        "rotate(90,34,520)"
    );

    if (!blade) {
      console.warn("NIBE FAN: Blade not found");
      return;
    }

    // Mittelpunkt und Animationsdauer

    const x = 34;
    const y = 520;
    const duration = 1.0;

    // Animationsgruppe am Lüftermittelpunkt

    const housing = document.createElementNS(ns, "g");

    housing.setAttribute(
      "transform",
      `translate(${x},${y})`
    );

    housing.style.display = "none";
    housing.style.pointerEvents = "none";

    // Bewegliche Lüfterschaufeln

    const rotor = document.createElementNS(ns, "g");

    // Originalgeometrie übernehmen

    const geometry = document.createElementNS(ns, "g");

    geometry.setAttribute(
      "transform",
      `translate(${-x},${-y})`
    );

    const animatedBlade = blade.cloneNode(false);

    animatedBlade.removeAttribute("id");
    animatedBlade.removeAttribute("data-path-index");

    geometry.appendChild(animatedBlade);
    rotor.appendChild(geometry);

    // Perspektivische Drehbewegung

    const animation = document.createElementNS(
      ns, "animateTransform"
    );

    animation.setAttribute("attributeName", "transform");
    animation.setAttribute("type", "scale");

    animation.setAttribute(
      "values",
      "1 1;1.3 0.08;1 1;1.3 0.08;1 1"
    );

    animation.setAttribute(
      "keyTimes",
      "0;0.25;0.5;0.75;1"
    );

    animation.setAttribute("calcMode", "spline");

    animation.setAttribute(
      "keySplines",
      "0.42 0 0.58 1;0.42 0 0.58 1;0.42 0 0.58 1;0.42 0 0.58 1"
    );

    animation.setAttribute("dur", `${duration}s`);
    animation.setAttribute("repeatCount", "indefinite");
    animation.setAttribute("begin", "indefinite");

    rotor.appendChild(animation);
    housing.appendChild(rotor);

    // Direkt neben dem Original einfügen

    blade.after(housing);

    this._fanElement = {
      blade,
      housing,
      rotor,
      animation,
      running: false
    };

    console.info("NIBE FAN: Animation initialized");

  }
  
  
  _updateFan() {

    if (!this._hass || !this._fanElement) {
      return;
    }

    const states = this._hass.states;

    const compressor =
      states[
        "sensor.acvm_270_display_zeile_1_verdichter"
      ]?.state === "1";

    const defrostOff =
      states[
        "sensor.acvm_270_display_zeile_1_defrost"
      ]?.state === "0";

    // Abgeleiteter Lüfterstatus

    const active = compressor && defrostOff;

    const fan = this._fanElement;

    // Nur bei Zustandsänderung eingreifen

    if (active === fan.running) {
      return;
    }

    if (active) {

      // Originale Lüfterschaufeln ausblenden

      fan.blade.style.visibility = "hidden";

      // Animation einblenden und starten

      fan.housing.style.display = "";
      fan.animation.beginElement();

    } else {

      // Animation stoppen und ausblenden

      fan.animation.endElement();
      fan.housing.style.display = "none";

      // Originale Lüfterschaufeln wieder anzeigen

      fan.blade.style.visibility = "";

    }

    fan.running = active;

  }
  
  
  _buildFire() {

    const ns = "http://www.w3.org/2000/svg";

    // Originales Kaminsymbol

    const fireplace = this._svg.querySelectorAll("image")[7];

    if (!fireplace) {
      console.warn("NIBE FIRE: Fireplace not found");
      return;
    }

    // Position und Größe der Flamme

    const x = 625;
    const y = 105;
    const scale = 1.2;

    // Animationsgruppe

    const fire = document.createElementNS(ns, "g");

    fire.setAttribute(
      "transform",
      `translate(${x},${y}) scale(${scale})`
    );

    fire.style.display = "none";
    fire.style.pointerEvents = "none";

    fire.innerHTML = `

      <!-- Äußere Flamme -->

      <path
        fill="#ff6600"
        d="M 0 20
           C -22 20 -25 0 -12 -15
           Q -14 0 -5 -5
           Q -12 -20 2 -30
           Q -1 -10 10 -5
           Q 16 -12 15 -18
           C 30 3 22 20 0 20 Z">

        <animate
          attributeName="d"
          dur="0.8s"
          repeatCount="indefinite"
          values="
            M 0 20
            C -22 20 -25 0 -12 -15
            Q -14 0 -5 -5
            Q -12 -20 2 -30
            Q -1 -10 10 -5
            Q 16 -12 15 -18
            C 30 3 22 20 0 20 Z;

            M 0 20
            C -22 20 -20 0 -17 -20
            Q -10 0 -5 -7
            Q -8 -20 7 -33
            Q 1 -10 10 -3
            Q 18 -8 19 -15
            C 28 3 22 20 0 20 Z;

            M 0 20
            C -22 20 -25 0 -12 -15
            Q -14 0 -5 -5
            Q -12 -20 2 -30
            Q -1 -10 10 -5
            Q 16 -12 15 -18
            C 30 3 22 20 0 20 Z
          "
        />

      </path>

      <!-- Innere Flamme -->

      <g>

        <path
          fill="#ffcc00"
          d="M 0 18
             C -14 18 -15 5 -7 -5
             Q -5 5 0 -2
             Q -4 -12 5 -17
             Q 3 -5 10 2
             C 17 13 10 18 0 18 Z"
        />

        <animateTransform
          attributeName="transform"
          type="translate"
          values="0 0;1 -3;-1 1;0 0"
          dur="0.55s"
          repeatCount="indefinite"
        />

      </g>

      <!-- Heller Flammenkern -->

      <ellipse
        cx="0"
        cy="13"
        rx="6"
        ry="5"
        fill="#fff3a0">

        <animate
          attributeName="opacity"
          values="0.7;1;0.8;0.7"
          dur="0.4s"
          repeatCount="indefinite"
        />

      </ellipse>

    `;

	// Brennkammer dauerhaft ausfüllen

	const chamber = document.createElementNS(ns, "path");

	chamber.setAttribute(
	  "d",
	  // mit rauchgasabgang
	  //"M 589 134 V 91 A 36 36 0 0 1 661 91 V 134 Z"
	  //geschlossen, oben zu schmal
	  //"M 589 134 V 91 C 589 65 600 58 625 58 C 650 58 661 65 661 91 V 134 Z"
	  "M 589 134 V 91 C 589 63 600 55 625 55 C 650 55 661 63 661 91 V 134 Z"
	);

	chamber.setAttribute("fill", "#292929");

	chamber.style.pointerEvents = "none";

	// Brennkammer über dem Originalbild einfügen

	fireplace.after(chamber);

	// Animierte Flamme über der Brennkammer einfügen

	chamber.after(fire);

    this._fireElement = {
      element: fire,
      running: false
    };

    console.info("NIBE FIRE: Animation initialized");

  }
  
  
  _updateFire() {

    if (!this._hass || !this._fireElement) {
      return;
    }

    const temperature = Number(
      this._hass.states[
        "sensor.wohnzimmer_kamin_monitor_ofenrohr_temperatur"
      ]?.state
    );

    const active =
      Number.isFinite(temperature) &&
      temperature > 50;

    const fire = this._fireElement;

    if (active === fire.running) {
      return;
    }

    fire.element.style.display =
      active ? "" : "none";

    fire.running = active;

  }


  _buildDebug() {
	

	console.table(
	  Array.from(
		this._svg.querySelectorAll("path:not(.nibe-flow)")
	  )
	  .map((path, index) => ({
		index,
		d: path.getAttribute("d"),
		stroke: path.getAttribute("stroke")
	  }))
	  .filter(item =>
		item.d?.includes("M 75 472.51") ||
		item.d?.includes("M 138 472")
	  )
	);
	// Eingebettete SVG-Bilder identifizieren

    const images = Array.from(
      this._svg.querySelectorAll("image")
    );

    images.forEach((img, index) => {

      img.style.pointerEvents = "all";
      img.style.cursor = "crosshair";

      img.addEventListener("mouseenter", () => {
        img.style.opacity = "0.4";
      });

      img.addEventListener("mouseleave", () => {
        img.style.opacity = "";
      });

      img.addEventListener("click", event => {

        event.stopPropagation();

        console.log("NIBE SVG IMAGE:", {
          index: index,
          x: img.getAttribute("x"),
          y: img.getAttribute("y"),
          width: img.getAttribute("width"),
          height: img.getAttribute("height"),
          transform: img.getAttribute("transform")
        });

      });

    });

    console.info(
      "NIBE DEBUG: " + images.length +
      " images registered"
    );
	  
	console.table(
      Array.from(this._svg.querySelectorAll(
        "path, line, polyline, rect, circle, ellipse"
      ))
      .filter(el =>
        !el.classList.contains("nibe-flow") &&
        el.getAttribute("stroke")?.toLowerCase() === "#b3ff66"
      )
      .map(el => ({
        tag: el.localName,
        d: el.getAttribute("d"),
        points: el.getAttribute("points"),
        transform: el.getAttribute("transform"),
        x: el.getBBox().x,
        y: el.getBBox().y,
        width: el.getBBox().width,
        height: el.getBBox().height
      }))
    );
	
	const originalPaths = Array.from(
      this._svg.querySelectorAll("path:not(.nibe-flow)")
    );

    originalPaths.forEach((path, index) => {
      if (
        //path.getAttribute("stroke")?.toLowerCase() === "#b3ff66"
		
		["#ff0000", "#007fff"].includes(
		  path.getAttribute("stroke")?.toLowerCase()
		)
      ) {
        console.log(
          //"NIBE GREEN [" + index + "]",
		  "NIBE HEATING [" + index + "]",
          path.getAttribute("d"),
          "Transform:",
          path.getAttribute("transform")
        );
      }
    });

	const paths = this._svg.querySelectorAll(
	  "path:not(.nibe-flow), polyline, line"
	);

    paths.forEach((path, index) => {

      const originalStyle = path.getAttribute("style");

      path.setAttribute("data-path-index", index);

      path.style.pointerEvents = "stroke";
      path.style.cursor = "crosshair";

      // Leitung beim Überfahren hervorheben

      path.addEventListener("mouseenter", () => {

        path.style.stroke = "#ffff00";
        path.style.strokeWidth = "5px";
        path.style.opacity = "1";

      });

      // Ursprüngliche Darstellung wiederherstellen

      path.addEventListener("mouseleave", () => {

        if (originalStyle === null) {
          path.removeAttribute("style");
        } else {
          path.setAttribute("style", originalStyle);
        }

        path.style.pointerEvents = "stroke";
        path.style.cursor = "crosshair";

      });

      // Informationen beim Anklicken ausgeben

      path.addEventListener("click", event => {

        event.stopPropagation();

        console.log("NIBE SVG PATH:", {
		  tag: path.localName,
          points: path.getAttribute("points"),
          x1: path.getAttribute("x1"),
          y1: path.getAttribute("y1"),
          x2: path.getAttribute("x2"),
          y2: path.getAttribute("y2"),
		  cx: path.getAttribute("cx"),
			cy: path.getAttribute("cy"),
			r: path.getAttribute("r"),
			rx: path.getAttribute("rx"),
			ry: path.getAttribute("ry"),
		  originalIndex: path.getAttribute("data-original-index"),
          index: index,
          d: path.getAttribute("d"),
          stroke: path.getAttribute("stroke"),
          fill: path.getAttribute("fill"),
          transform: path.getAttribute("transform"),
          length: path.getTotalLength()
		  
        });

      });

    });

    console.info(
      "NIBE DEBUG: " +
      paths.length +
      " paths registered"
    );

  }

  
  _buildSensors() {

    const ns = "http://www.w3.org/2000/svg";

    const viewBox = this._svg.viewBox.baseVal;

    const layer = document.createElementNS(ns, "g");

    layer.setAttribute("id", "nibe-sensor-layer");

    this._sensorElements = [];

    for (const [entity, x, y, decimals] of this._sensors) {

      const text = document.createElementNS(ns, "text");

      // Prozentposition in SVG-Koordinaten umrechnen

      text.setAttribute(
        "x",
        viewBox.x + viewBox.width * x / 100
      );

      text.setAttribute(
        "y",
        viewBox.y + viewBox.height * y / 100
      );

      text.setAttribute("class", "sensor-value");

      text.setAttribute("data-entity", entity);

      text.textContent = "---";

      // HA Entitätsdialog öffnen

      text.addEventListener("click", event => {

        event.stopPropagation();

        this.dispatchEvent(
          new CustomEvent("hass-more-info", {
            detail: {
              entityId: entity
            },
            bubbles: true,
            composed: true
          })
        );

      });

      layer.appendChild(text);

      this._sensorElements.push({
        entity,
        decimals,
        element: text
      });

    }

    // Sensorebene über der Originalgrafik einfügen

    this._svg.appendChild(layer);

    console.info(
      "NIBE HYDRAULIC: " +
      this._sensorElements.length +
      " sensors initialized"
    );

  }
    

  _buildIcons() {

    const viewBox = this._svg.viewBox.baseVal;

    const container = this.shadowRoot
      .getElementById("hydraulic-container");

    // Separate HTML-Ebene außerhalb des SVG

    const layer = document.createElement("div");

    layer.id = "nibe-icon-layer";

    this._iconElements = [];

    // Abmessungen in SVG-Einheiten

    const size = 34;
    const iconSize = 28;

    for (const config of this._icons) {

      // HTML-Container für das MDI-Icon

      const wrapper = document.createElement("div");

      wrapper.classList.add("hydraulic-icon");

      wrapper.setAttribute(
        "data-entity",
        config.entity
      );

      // Prozentuale Positionierung

      wrapper.style.left = `${config.x}%`;
      wrapper.style.top = `${config.y}%`;

      // Proportionale Skalierung

      wrapper.style.width =
        `${size / viewBox.width * 100}cqw`;

      wrapper.style.height =
        `${size / viewBox.width * 100}cqw`;

      wrapper.style.setProperty(
        "--icon-size",
        `${iconSize / viewBox.width * 100}cqw`
      );

      if (config.toggle) {
        wrapper.classList.add("clickable");
      }

      // Original Home Assistant MDI-Icon

      const icon = document.createElement("ha-icon");

      icon.setAttribute("icon", config.icon);

      wrapper.appendChild(icon);

      // Schaltfunktion oder Entitätsdialog

      wrapper.addEventListener("click", event => {

        event.stopPropagation();

        const state =
          this._hass?.states[config.entity];

        if (!state ||
            state.state === "unavailable" ||
            state.state === "unknown") {
          return;
        }

        if (config.toggle) {

          const domain = config.entity.split(".")[0];

          this._hass.callService(
            domain,
            "toggle",
            {
              entity_id: config.entity
            }
          ).catch(error => {
            console.error(
              "NIBE HYDRAULIC: Toggle error",
              error
            );
          });

        } else {

          this.dispatchEvent(
            new CustomEvent("hass-more-info", {
              detail: {
                entityId: config.entity
              },
              bubbles: true,
              composed: true
            })
          );

        }

      });

      // Anfangszustand

      wrapper.style.visibility =
        config.hideWhenOff ? "hidden" : "visible";

      wrapper.style.color = "grey";

      layer.appendChild(wrapper);

      this._iconElements.push({
        config,
        wrapper,
        icon
      });

    }

    // HTML-Ebene über dem SVG einfügen

    container.appendChild(layer);

    console.info(
      "NIBE HYDRAULIC: " +
      this._iconElements.length +
      " HTML overlay icons initialized"
    );

  }
  

  
  _updateFlows() {

    if (!this._hass) {
      return;
    }

    const states = this._hass.states;

    // Nibe interne Umwälzpumpe

    const pump = Number(
      states[
        "sensor.nibe_acvm_270_split_pumpengeschwindigkeit"
      ]?.state
    );

    const heating =
      states[
        "sensor.acvm_270_display_zeile_1_heizung"
      ]?.state === "1";

    const hotwater =
      states[
        "sensor.acvm_270_display_zeile_1_brauchwasser"
      ]?.state === "1";

    const pumpRunning =
      states[
        "sensor.acvm_270_display_zeile_1_pumpe"
      ]?.state === "1";

    // Pufferspeicher-Umwälzpumpe

    const buffer =
      states[
        "switch.puffer_umwalzpumpe"
      ]?.state === "on";

    // Kamin-Umwälzpumpe

    const fireplace =
      states[
        "binary_sensor.garage_ofen_umwalzpumpe_status"
      ]?.state === "on";

    // Verdichterstatus

    const compressor =
      states[
        "sensor.acvm_270_display_zeile_1_verdichter"
      ]?.state === "1";

    // Abtaustatus

    const defrost =
      states[
        "sensor.acvm_270_display_zeile_1_defrost"
      ]?.state === "1";

    // Verdichterfrequenz

    const frequencyActual = Number(
      states[
        "sensor.nibe_acvm_270_split_verd_freq_ist"
      ]?.state
    );

    const frequencyTarget = Number(
      states[
        "sensor.nibe_acvm_270_split_verd_freq_soll"
      ]?.state
    );

    // Ersatzwert bei fehlender Ist-Frequenz

    const frequency =
      Number.isFinite(frequencyActual) &&
      frequencyActual > 0
        ? frequencyActual
        : Number.isFinite(frequencyTarget) &&
          frequencyTarget > 0
            ? frequencyTarget
            : 40;

    // Betriebszustände der Kreisläufe

    const circuits = {

      heating: {

        active:
          heating &&
          //!hotwater &&
          pumpRunning &&
          Number.isFinite(pump) &&
          pump > 0,

        duration:
          Number.isFinite(pump) && pump > 0
            ? 100 / Math.min(pump, 100)
            : 1

      },

      buffer: {

        active: buffer,
        duration: 1.5

      },

      fireplace: {

        active: fireplace,
        duration: 1.5

      },

      refrigerant: {

        active: compressor,

        duration:
          60 / Math.max(15, Math.min(frequency, 120)),

        reverse: defrost

      }

    };

    // Jeden Leitungspfad aktualisieren

    for (const item of this._flowElements) {

      const circuit =
        circuits[item.config.circuit];

      const active =
        circuit?.active === true;

      const duration =
        circuit?.duration ?? 1.5;

      // Animation ein- und ausschalten

      item.element.classList.toggle(
        "active",
        active
      );

      // Fließrichtung bestimmen

      const reverse =
        Boolean(item.config.reverse) !==
        Boolean(circuit?.reverse);

      item.element.classList.toggle(
        "reverse",
        reverse
      );

      // Animationsgeschwindigkeit

      const durationValue = duration + "s";

      if (
        item.element.style.getPropertyValue(
          "--flow-duration"
        ) !== durationValue
      ) {

        item.element.style.setProperty(
          "--flow-duration",
          durationValue
        );

      }

    }

  }


  
  
  _updateIcons() {

    if (!this._hass) {
      return;
    }

    for (const item of this._iconElements) {

      const config = item.config;

      const state =
        this._hass.states[config.entity]?.state;

      const available =
        state !== undefined &&
        state !== "unknown" &&
        state !== "unavailable";

      const active =
        state === "on" ||
        state === "1";

      // Farbe abhängig vom Zustand

      const color = !available
        ? "grey"
        : active
          ? config.onColor
          : config.offColor || "grey";

      if (item.wrapper.style.color !== color) {
        item.wrapper.style.color = color;
      }

      // Heizstufen nur bei Aktivität anzeigen

      const visibility =
        config.hideWhenOff && (!active || !available)
          ? "hidden"
          : "visible";

	  if (item.wrapper.style.visibility !== visibility) {
	    item.wrapper.style.visibility = visibility;
	  }

      // Nicht verfügbare Entitäten kennzeichnen

      item.wrapper.classList.toggle(
        "unavailable",
        !available
      );

    }

  }




  // Home Assistant Live-Daten

  set hass(hass) {

    this._hass = hass;

    this._update();

  }


  _update() {

    if (!this._initialized ||
        !this._hass ||
        !this._svg) {
      return;
    }

    for (const sensor of this._sensorElements) {

      const state = this._hass.states[sensor.entity];

      let value = "---";

      const available =
        state &&
        state.state !== "unknown" &&
        state.state !== "unavailable";

      if (available) {

        const raw = state.state;

        const number = Number(raw);

        const unit =
          state.attributes.unit_of_measurement || "";

        if (raw.trim() !== "" &&
            Number.isFinite(number)) {

          value = number.toLocaleString("de-DE", {
            minimumFractionDigits: sensor.decimals,
            maximumFractionDigits: sensor.decimals,
            useGrouping: false
          });

        } else {

          value = raw;

        }

        if (unit) {
          value += " " + unit;
        }

      }

      // Nur bei Änderung aktualisieren

      if (sensor.element.textContent !== value) {
        sensor.element.textContent = value;
      }

      sensor.element.classList.toggle(
        "unavailable",
        !available
      );

    }
	
	this._updateIcons();
	this._updateFlows();
	this._updatePumps();
	this._updateFan();
	this._updateFire();

  }


  getCardSize() {
    return 6;
  }

}

// Custom Card registrieren

if (!customElements.get("nibe-hydraulic-card")) {

  customElements.define(
    "nibe-hydraulic-card",
    NibeHydraulicCard
  );

}

window.customCards = window.customCards || [];

if (!window.customCards.some(
  card => card.type === "nibe-hydraulic-card"
)) {

  window.customCards.push({
    type: "nibe-hydraulic-card",
    name: "Nibe Hydraulic Card",
    description: "Dynamisches Nibe Hydraulikschema"
  });

}

console.info("NIBE HYDRAULIC CARD v0.3 loaded");
