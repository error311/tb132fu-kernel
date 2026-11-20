/* SPDX-License-Identifier: GPL-2.0-only */
/* Only final supplier shutdown seals this gate. Earlier display shutdown
 * commands retain the ordinary path. Readers cover actual publication/free,
 * including already queued destroy work, not merely an earlier flag sample.
 */
static void cmdq_terminal_shutdown(struct cmdq *cmdq);

bool cmdq_mbox_terminal_guard_begin(struct mbox_chan *chan, struct cmdq_terminal_guard *guard)
{
	struct cmdq *cmdq;

	guard->gate = NULL;
	if (!chan || !chan->mbox || chan->mbox->ops != &cmdq_mbox_chan_ops)
		return true;
	cmdq = container_of(chan->mbox, struct cmdq, mbox);
	if (!cmdq->terminal_supported)
		return true;
	/* A completion may own chan->lock while a submitter owns another read
	 * side. Never block such a callback behind a pending terminal writer.
	 */
	if (!down_read_trylock(&cmdq->terminal_gate))
		return false;
	guard->gate = &cmdq->terminal_gate;
	return true;
}

void cmdq_mbox_terminal_guard_end(struct cmdq_terminal_guard *guard)
{
	if (guard->gate)
		up_read(guard->gate);
}

bool cmdq_mbox_terminal_channel_held(struct mbox_chan *chan)
{
	struct cmdq *cmdq;

	if (!chan || !chan->mbox || chan->mbox->ops != &cmdq_mbox_chan_ops)
		return false;
	cmdq = container_of(chan->mbox, struct cmdq, mbox);
	return READ_ONCE(cmdq->terminal_closed);
}

