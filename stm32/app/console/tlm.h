#ifndef TLM_H
#define TLM_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Telemetry views. OFF is the default: an unattended robot should not flood the
 * console, and the binary scope frames are cheaper to interpret than text.
 */
typedef enum {
	TLM_VIEW_OFF = 0,
	TLM_VIEW_MOTOR,
	TLM_VIEW_IMU,
	TLM_VIEW_ALL
} TlmView;

/* Register the binary scope channels with the RTT layer. Call once at start-up. */
void tlm_configure_channels(void);

/* Switch the periodic text view. Called from the console and from tlm.c itself. */
void tlm_set_view(TlmView view);
TlmView tlm_get_view(void);

#ifdef __cplusplus
}
#endif

#endif /* TLM_H */
