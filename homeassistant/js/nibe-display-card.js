const nibeFont = new FontFace(
  "NibeLCD",
  "url('/local/LEDCalculator.woff2')"
);

nibeFont.load()
  .then(font => {
    document.fonts.add(font);
    console.info("Nibe: LCD font loaded");
  })
  .catch(error => {
    console.error("Nibe: LCD font error", error);
  });

class NibeDisplayCard extends HTMLElement {

  constructor() {
    super();
    this.attachShadow({ mode: "open" });
    this._initialized = false;
  }

  setConfig(config) {
    this.config = config;
    this.topic = config.topic || "nibe/key";

    if (!this._initialized) {
      this._build();
    }
  }

  _build() {

    const base = "/local/nibe/";

    const mdiIcon = (
      icon, x, y, width, height, size, id = ""
    ) => `
      <div
        ${id ? `id="${id}"` : ""}
        class="overlay-icon ${id ? "status" : ""}"
        style="
          left: ${x / 620 * 100}%;
          top: ${y / 310 * 100}%;
          width: ${width / 620 * 100}%;
          height: ${height / 310 * 100}%;
          --icon-size: ${size / 620 * 100}cqw;
        ">
        <ha-icon icon="${icon}"></ha-icon>
      </div>
    `;

    this.shadowRoot.innerHTML = `
	
      <style>

        :host {
          display: block;
        }

        ha-card {
          overflow: hidden;
          padding: 0;
          background: transparent;
		  position: relative;
		  container-type: inline-size;
        }

        svg {
          display: block;
          width: 100%;
          height: auto;
          user-select: none;
        }
				
		/* Separate HTML-Icon-Ebene */

		.icon-overlay {
		  position: absolute;
		  inset: 0;
		  pointer-events: none;
		  z-index: 1;
		}

		.overlay-icon {
		  position: absolute;
		  display: flex;
		  align-items: center;
		  justify-content: center;
		  color: #000;
		  pointer-events: none;
		}

		.overlay-icon ha-icon {
		  display: block;
		  flex-shrink: 0;
		  --mdc-icon-size: var(--icon-size);
		}


        .lcd {
          font-family: NibeLCD, monospace;
          fill: #101808;
        }

        .key {
          cursor: pointer;
          outline: none;
        }

        .key .hitbox {
          fill: transparent;
          transition: fill 0.1s;
        }

        .key:hover .hitbox {
          fill: rgba(255,255,255,0.12);
        }

        .key:active .hitbox {
          fill: rgba(0,0,0,0.22);
        }

        .key:focus-visible .hitbox {
          stroke: white;
          stroke-width: 2;
        }

        .status {
          visibility: hidden;
          pointer-events: none;
        }

      </style>

      <ha-card>
        <svg viewBox="0 0 620 310"
             xmlns="http://www.w3.org/2000/svg">

          <defs>
            <clipPath id="panel-clip">
              <rect x="0" y="0"
                    width="620" height="310"
                    rx="14"/>
            </clipPath>
          </defs>

          <!-- Hintergrund -->

          <g clip-path="url(#panel-clip)">
            <rect width="620" height="310"
                  fill="#999999"/>

            <rect x="93" y="0"
                  width="434" height="310"
                  fill="#98d557"/>
          </g>

          <!-- Displayzeilen -->

          <g class="lcd">

            <text id="line2"
                  x="310" y="176"
                  font-size="50"
                  text-anchor="middle">
            </text>

            <text id="line3"
                  x="103" y="230"
                  font-size="35">
            </text>

            <text id="line4a"
                  x="103" y="277"
                  font-size="35">
            </text>

            <text id="line4b"
                  x="505" y="277"
                  font-size="35"
                  text-anchor="end">
            </text>

          </g>


          <!-- Statuszeile oben -->

          <!-- Verdichter -->

          <image id="verdichter"
                 class="status"
                 href="${base}compressor_bl.svg"
                 x="118" y="65"
                 width="50" height="50"/>

          <!-- Heizstab -->

          <image id="heizstab"
                 class="status"
                 href="${base}lightning_bl.svg"
                 x="185" y="65"
                 width="42" height="50"/>


          <!-- Brauchwasser -->

          <!-- Pumpe -->

          <image id="pumpe"
                 class="status"
                 href="${base}pump_bl.svg"
                 x="310" y="65"
                 width="50" height="50"/>

          <!-- Heizung -->

          <image id="heizung"
                 class="status"
                 href="${base}radiator_bl.svg"
                 x="390" y="65"
                 width="50" height="50"/>

          <!-- Abtauung -->

          <image id="defrost"
                 class="status"
                 href="${base}defrost_bl.svg"
                 x="460" y="65"
                 width="50" height="50"/>

          <!-- Taste Betriebsmodus -->

          <g class="key"
             data-payload="8"
             role="button"
             tabindex="0"
             aria-label="Betriebsmodus">

            <rect class="hitbox"
                  x="0" y="0"
                  width="93" height="103"/>

            <image href="${base}mode_bl2.svg"
                   x="8" y="15"
                   width="77" height="77"/>

          </g>

		 <!-- Taste Brauchwasser -->

		 <g class="key"
		    data-payload="10"
		    role="button"
		    tabindex="0"
		    aria-label="Brauchwasser">

		   <rect class="hitbox"
		 	 	x="0" y="103"
		 		width="93" height="103"/>

		 </g>

			<!-- Taste Home -->

			<g class="key"
			   data-payload="20"
			   role="button"
			   tabindex="0"
			   aria-label="Home">

			  <rect class="hitbox"
					x="0" y="206"
					width="93" height="104"/>

			</g>

			<!-- Taste Plus -->

			<g class="key"
			   data-payload="1"
			   role="button"
			   tabindex="0"
			   aria-label="Plus">

			  <rect class="hitbox"
					x="527" y="0"
					width="93" height="103"/>

			</g>

			<!-- Taste Minus -->

			<g class="key"
			   data-payload="2"
			   role="button"
			   tabindex="0"
			   aria-label="Minus">

			  <rect class="hitbox"
					x="527" y="103"
					width="93" height="103"/>

			</g>
			
			<!-- Taste Enter -->

			<g class="key"
			   data-payload="4"
			   role="button"
			   tabindex="0"
			   aria-label="Enter">

			  <rect class="hitbox"
					x="527" y="206"
					width="93" height="104"/>

			</g>


        </svg>


        <!-- HTML Icon Overlay -->

        <div class="icon-overlay">

          <!-- Bedientasten links -->

          ${mdiIcon("mdi:faucet", 8, 115, 77, 77, 76)}
          ${mdiIcon("mdi:home", 8, 207, 77, 77, 76)}

          <!-- Bedientasten rechts -->

          ${mdiIcon("mdi:plus-circle", 535, 17, 77, 77, 76)}
          ${mdiIcon("mdi:minus-circle", 535, 115, 77, 77, 76)}
          ${mdiIcon("mdi:location-enter", 535, 207, 77, 77, 76)}

          <!-- LCD Statuszeile oben -->

          ${mdiIcon("mdi:alpha-a", 105, 20, 30, 30, 30, "byte1_a")}
          ${mdiIcon("mdi:roman-numeral-1", 159, 20, 30, 30, 30, "stufe_1")}
          ${mdiIcon("mdi:roman-numeral-2", 180, 20, 30, 30, 30, "stufe_2")}
          ${mdiIcon("mdi:roman-numeral-3", 205, 20, 30, 30, 30, "stufe_3")}
          ${mdiIcon("mdi:alpha-a", 235, 20, 30, 30, 30, "byte2_a")}

          <!-- LCD Brauchwasser -->

          ${mdiIcon("mdi:faucet", 245, 65, 50, 50, 50, "brauchwasser")}

        </div>

      </ha-card>
    `;

    // Tasten registrieren


    this.shadowRoot
      .querySelectorAll("[data-payload]")
      .forEach(key => {

        const send = () => {
          this._sendKey(key.dataset.payload);
        };

        key.addEventListener("click", send);

        key.addEventListener("keydown", event => {
          if (event.key === "Enter" ||
              event.key === " ") {
            event.preventDefault();
            send();
          }
        });

      });

    // Displayelemente zwischenspeichern

    this._lines = {
      line2: "sensor.acvm_270_display_zeile_2",
      line3: "sensor.acvm_270_display_zeile_3",
      line4a: "sensor.acvm_270_display_zeile_4a",
      line4b: "sensor.acvm_270_display_zeile_4b"
    };

    this._status = [
      "byte1_a",
      "stufe_1",
      "stufe_2",
      "stufe_3",
      "byte2_a",
      "verdichter",
      "heizstab",
      "brauchwasser",
      "pumpe",
      "heizung",
      "defrost"
    ];

    this._initialized = true;

    this._update();
  }

  // Home Assistant Live-Daten

  set hass(hass) {
    this._hass = hass;
    this._update();
  }

  _update() {

    if (!this._initialized || !this._hass) {
      return;
    }

    // Displaytexte aktualisieren

    for (const [id, entity] of
         Object.entries(this._lines)) {

      const element =
        this.shadowRoot.getElementById(id);

      let value =
        this._hass.states[entity]?.state ?? "";

      if (value === "unknown" ||
          value === "unavailable") {
        value = "---";
      }

      if (element.textContent !== value) {
        element.textContent = value;
      }

    }

    // Statussymbole aktualisieren

    for (const id of this._status) {

      const entity =
        "sensor.acvm_270_display_zeile_1_" + id;

      const state =
        this._hass.states[entity]?.state;

      const element =
        this.shadowRoot.getElementById(id);

      const visibility =
        state === "1" ? "visible" : "hidden";

      if (element.style.visibility !== visibility) {
        element.style.visibility = visibility;
      }

    }

  }

  // MQTT-Tastenbefehl

  _sendKey(payload) {

    if (!this._hass) {
      return;
    }

    this._hass.callService("mqtt", "publish", {
      topic: this.topic,
      payload: String(payload),
      qos: 2,
      retain: false
    }).catch(error => {
      console.error("Nibe MQTT error:", error);
    });

  }

  getCardSize() {
    return 3;
  }

}

// Custom Card registrieren

if (!customElements.get("nibe-display-card")) {

  customElements.define(
    "nibe-display-card",
    NibeDisplayCard
  );

}

window.customCards = window.customCards || [];

if (!window.customCards.some(
  card => card.type === "nibe-display-card"
)) {

  window.customCards.push({
    type: "nibe-display-card",
    name: "Nibe Display Card",
    description: "Nibe ACVM 270 LCD Bedienfeld"
  });

}

console.info("NIBE DISPLAY CARD v0.1 loaded");
