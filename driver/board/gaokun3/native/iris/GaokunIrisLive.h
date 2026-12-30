// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "QcomIrisSession.h"
#ifdef __cplusplus
extern "C" {
#endif
struct qcom_iris_buffer_query gk_iris_query(const struct qcom_iris_session *);
int gk_iris_allocate(struct qcom_iris_session *, uint32_t);
void gk_iris_free(struct qcom_iris_session *, struct qcom_iris_internal *);
int gk_iris_reply(struct qcom_iris_session *,const void *,uint32_t);
void gk_iris_quarantine(struct qcom_iris_session *,uint32_t);
#ifdef __cplusplus
}
#endif
